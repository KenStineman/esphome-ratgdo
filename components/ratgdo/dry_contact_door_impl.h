#pragma once

// Definitions for DryContactDoor (dry_contact_door.h). dry_contact.cpp defines
// RATGDO_DRY_CONTACT_DOOR_IMPL and includes this once; the guard keeps it out of the main.cpp
// ESPHome generates, which includes every header in the component. The including file supplies TAG
// and the ESP_LOG macros, millis() and scheduler_ids. Host supplies limits_, door_state_, toggle_,
// ratgdo_ (door_state, received(), set_timeout(), cancel_timeout(), closing_delay with a closing
// delay, door_action_delayed), tx_pin_, discrete_open_pin_ and discrete_close_pin_
// (digital_write()), and for a move to a position ratgdo_'s door_position, opening_duration and
// closing_duration.

#ifdef RATGDO_DRY_CONTACT_DOOR_IMPL

#include "dry_contact_door.h"

namespace esphome::ratgdo::dry_contact {

template <typename Host>
void DryContactDoor<Host>::set_open_limit(bool state)
{
    ESP_LOGD(TAG, "Set open_limit_reached to %d", state);
    this->host_()->limits_.last_open_limit = this->host_()->limits_.open_limit_reached;
    this->host_()->limits_.last_close_limit = false;
    this->host_()->limits_.open_limit_reached = state;
    this->send_door_state();
}

template <typename Host>
void DryContactDoor<Host>::set_close_limit(bool state)
{
    ESP_LOGD(TAG, "Set close_limit_reached to %d", state);
    this->host_()->limits_.last_close_limit = this->host_()->limits_.close_limit_reached;
    this->host_()->limits_.last_open_limit = false;
    this->host_()->limits_.close_limit_reached = state;
    this->send_door_state();
}

template <typename Host>
void DryContactDoor<Host>::send_door_state()
{
    if (this->host_()->limits_.open_limit_reached) {
        this->host_()->door_state_ = DoorState::OPEN;
    } else if (this->host_()->limits_.close_limit_reached) {
        this->host_()->door_state_ = DoorState::CLOSED;
    } else if (this->host_()->limits_.last_close_limit) {
        this->host_()->door_state_ = DoorState::OPENING;
    } else if (this->host_()->limits_.last_open_limit) {
        this->host_()->door_state_ = DoorState::CLOSING;
    } else if (this->host_()->door_state_ != DoorState::UNKNOWN) {
        // Neither limit is reached and neither just changed (a sync rereads them): nothing new,
        // and the door may have stopped since the move this cached
        return;
    }

    this->report(this->host_()->door_state_);
}

// While the door is closing, a check more than BEAM_BREAK_MARGIN below the learned pulse rate is a
// beam break: someone walking through it still leaves a few pulses, so the zero-pulse obstructed
// check misses it, while the opener reverses the door. The rate is a block average of the last
// PULSE_AVERAGE_CHECKS clear checks, leaving out only the beam breaks, so whenever the door is not
// closing it follows the sensor, also after a drop in its pulse rate.
// A check with no pulses, or before the sensor has settled awake, is left to the zero-pulse
// asleep/obstructed check, so a sleeping sensor never reads as a beam break. The rate carries
// over a sleep, so a sensor that sleeps between moves is checked once it settles awake in a close;
// one that now pulses slower is learned while the door opens, or at rest if it stays awake.
template <typename Host>
bool DryContactDoor<Host>::beam_break(uint32_t pulses, uint32_t elapsed_ms, bool awake)
{
    Host* h = this->host_();
    if (!awake || pulses == 0) {
        return false;
    }
    const float pulses_per_check = static_cast<float>(pulses) * CHECK_PERIOD / elapsed_ms;
    if (*h->ratgdo_->door_state == DoorState::CLOSING && h->pulse_average_ > 0
        && pulses_per_check < h->pulse_average_ - BEAM_BREAK_MARGIN) {
        return true;
    }
    if (pulses > PULSES_LOWER_LIMIT) {
        h->pulse_sum_ += pulses_per_check;
        if (++h->pulse_checks_ == PULSE_AVERAGE_CHECKS) {
            h->pulse_average_ = h->pulse_sum_ / PULSE_AVERAGE_CHECKS;
            h->pulse_sum_ = 0;
            h->pulse_checks_ = 0;
        }
    }
    return false;
}

template <typename Host>
void DryContactDoor<Host>::door_action(DoorAction action)
{
    // Encoder builds do not have physical limit switches
    // so `limits_` is never updated. Instead, we rely on the derived `door_state`
    // which correctly reflects the software-calibrated limits.
#ifdef RATGDO_USE_ENCODER
    auto current_state = *this->host_()->ratgdo_->door_state;
    if (action == DoorAction::OPEN && current_state == DoorState::OPEN) {
        ESP_LOGW(TAG, "The door is already fully open. Ignoring door action: %s", LOG_STR_ARG(DoorAction_to_string(action)));
        return;
    }
    if (action == DoorAction::CLOSE && current_state == DoorState::CLOSED) {
        ESP_LOGW(TAG, "The door is already fully closed. Ignoring door action: %s", LOG_STR_ARG(DoorAction_to_string(action)));
        return;
    }
#else
    if (action == DoorAction::OPEN && this->host_()->limits_.open_limit_reached) {
        ESP_LOGW(TAG, "The door is already fully open. Ignoring door action: %s", LOG_STR_ARG(DoorAction_to_string(action)));
        return;
    }
    if (action == DoorAction::CLOSE && this->host_()->limits_.close_limit_reached) {
        ESP_LOGW(TAG, "The door is already fully closed. Ignoring door action: %s", LOG_STR_ARG(DoorAction_to_string(action)));
        return;
    }
#endif

    ESP_LOG1(TAG, "Door action: %s", LOG_STR_ARG(DoorAction_to_string(action)));

    if (action == DoorAction::OPEN && this->host_()->discrete_open_pin_ != nullptr) {
        this->host_()->discrete_open_pin_->digital_write(1);
        this->host_()->ratgdo_->set_timeout(500, [this] {
            this->host_()->discrete_open_pin_->digital_write(0);
        });
    }

    if (action == DoorAction::CLOSE && this->host_()->discrete_close_pin_ != nullptr) {
        this->host_()->discrete_close_pin_->digital_write(1);
        this->host_()->ratgdo_->set_timeout(500, [this] {
            this->host_()->discrete_close_pin_->digital_write(0);
        });
    }

    this->host_()->tx_pin_->digital_write(1); // Single button control
    this->host_()->ratgdo_->set_timeout(500, [this] {
        this->host_()->tx_pin_->digital_write(0);
    });
    this->host_()->toggle_.next_press_ms = millis() + ToggleSequence::MIN_PRESS_INTERVAL_MS;
}

/*************************** TOGGLE SEQUENCE ***************************/

// With toggle behavior set (toggle_while_closing), OPEN, CLOSE and STOP are reached one toggle at a
// time, replanned from each resolved state. A toggle while opening or closing stops or reverses
// the door, per the settings. A toggle on a stopped door moves it opposite to its last direction;
// at a limit it moves the door away. A request that toggles cannot reach while the door moves
// waits for the limit. The states the toggles lead to are reported as they are sent, since
// limit switches report nothing between the limits.

template <typename Host>
void DryContactDoor<Host>::report(DoorState state)
{
    auto* ratgdo = this->host_()->ratgdo_;
    const DoorState before = *ratgdo->door_state;
    ratgdo->received(state);
    const DoorState after = *ratgdo->door_state;
    if (after != before) {
        this->on_resolved(after);
    }
}

template <typename Host>
void DryContactDoor<Host>::request(DoorAction action)
{
    auto& t = this->host_()->toggle_;
    t.move_ms = 0; // a new command ends a move waiting to start
    if (action == DoorAction::TOGGLE) {
        if (t.request != DoorAction::UNKNOWN) {
            ESP_LOGD(TAG, "Toggle pressed, dropping %s", LOG_STR_ARG(DoorAction_to_string(t.request)));
        }
        const bool delayed = t.delayed_press;
        this->cancel_request();
        if (delayed) {
            ESP_LOGD(TAG, "Delayed press cancelled");
            return; // the Toggle calls off the press waiting out the closing delay
        }
        // One press; where it leads is reported when the settings tell
        this->send_press(DoorAction::TOGGLE, this->state_after_toggle(*this->host_()->ratgdo_->door_state));
        return;
    }
    if (action != DoorAction::OPEN && action != DoorAction::CLOSE && action != DoorAction::STOP) {
        return;
    }
    if (t.request != DoorAction::UNKNOWN) {
        ESP_LOGD(TAG, "Request changed from %s to %s", LOG_STR_ARG(DoorAction_to_string(t.request)),
            LOG_STR_ARG(DoorAction_to_string(action)));
        t.request = action;
        t.toggles = 0;
        if (t.delayed_press) {
            // The delayed press was not sent: replan from the current state
            this->cancel_step();
            this->step();
        }
        return;
    }
    if (this->request_reached(action, *this->host_()->ratgdo_->door_state)) {
        return;
    }
    t.request = action;
    t.toggles = 0;
    this->step();
}

template <typename Host>
bool DryContactDoor<Host>::request_reached(DoorAction action, DoorState state) const
{
    switch (action) {
    case DoorAction::OPEN:
        return state == DoorState::OPENING || state == DoorState::OPEN;
    case DoorAction::CLOSE:
        return state == DoorState::CLOSING || state == DoorState::CLOSED;
    case DoorAction::STOP:
        return state != DoorState::OPENING && state != DoorState::CLOSING;
    default:
        return true;
    }
}

// UNKNOWN: at a limit, or STOPPED with no known direction
template <typename Host>
DoorState DryContactDoor<Host>::state_after_toggle(DoorState state) const
{
    const auto& t = this->host_()->toggle_;
    if (state == DoorState::OPENING || state == DoorState::CLOSING) {
        const DryContactBehavior behavior = state == DoorState::OPENING ? t.while_opening : t.while_closing;
        if (behavior == DryContactBehavior::STOP) {
            return DoorState::STOPPED;
        }
        return state == DoorState::OPENING ? DoorState::CLOSING : DoorState::OPENING;
    }
    if (state == DoorState::STOPPED && t.last_direction == DoorState::OPENING) {
        return DoorState::CLOSING;
    }
    if (state == DoorState::STOPPED && t.last_direction == DoorState::CLOSING) {
        return DoorState::OPENING;
    }
    return DoorState::UNKNOWN;
}

// Whether toggles alone, starting from state, reach the action
template <typename Host>
bool DryContactDoor<Host>::reachable(DoorAction action, DoorState state) const
{
    for (uint8_t i = 0; i < ToggleSequence::MAX_TOGGLES; i++) {
        if (this->request_reached(action, state)) {
            return true;
        }
        const DoorState next = this->state_after_toggle(state);
        if (next == DoorState::UNKNOWN) {
            return true;
        }
        state = next;
    }
    return false;
}

template <typename Host>
void DryContactDoor<Host>::step()
{
    auto& t = this->host_()->toggle_;
    if (t.request == DoorAction::UNKNOWN) {
        return;
    }
    const DoorState state = *this->host_()->ratgdo_->door_state;
    if (this->request_reached(t.request, state)) {
        ESP_LOGD(TAG, "%s done, door %s", LOG_STR_ARG(DoorAction_to_string(t.request)),
            LOG_STR_ARG(DoorState_to_string(state)));
        t.request = DoorAction::UNKNOWN;
        return;
    }
    const int32_t wait = static_cast<int32_t>(t.next_press_ms - millis());
    if (wait > 0) {
        this->host_()->ratgdo_->set_timeout(scheduler_ids::TIMEOUT_DRY_CONTACT_STEP, static_cast<uint32_t>(wait),
            [this] { this->step(); });
        return;
    }
    const DoorState expected = this->state_after_toggle(state);
    if (expected == DoorState::UNKNOWN) {
        // At a limit, or stopped with no known direction: one press of the request, which the
        // limit switches report
        this->send_press(t.request, expected);
        return;
    }
    if ((state == DoorState::OPENING || state == DoorState::CLOSING) && !this->reachable(t.request, state)) {
        // on_resolved() continues at the limit
        ESP_LOGD(TAG, "%s not reached by toggles while %s, waiting for the limit", LOG_STR_ARG(DoorAction_to_string(t.request)),
            LOG_STR_ARG(DoorState_to_string(state)));
        return;
    }
    if (++t.toggles > ToggleSequence::MAX_TOGGLES) {
        ESP_LOGW(TAG, "%s not reached after %u toggles, giving up", LOG_STR_ARG(DoorAction_to_string(t.request)),
            ToggleSequence::MAX_TOGGLES);
        t.request = DoorAction::UNKNOWN;
        return;
    }
    ESP_LOGD(TAG, "Toggle while %s, expecting %s (%s)", LOG_STR_ARG(DoorState_to_string(state)),
        LOG_STR_ARG(DoorState_to_string(expected)), LOG_STR_ARG(DoorAction_to_string(t.request)));
    this->send_press(DoorAction::TOGGLE, expected);
}

// A press: TOGGLE, whose expected state is reported, or with expected UNKNOWN the press as given,
// which the limit switches report and which ends the request. Only a press that starts the door
// closing waits for the closing delay; a stop goes out at once
template <typename Host>
void DryContactDoor<Host>::send_press(DoorAction press, DoorState expected)
{
    auto& t = this->host_()->toggle_;
    t.expected = expected;
    auto send = [this, press] {
        auto& t = this->host_()->toggle_;
        this->cancel_step();
        if (t.expected == DoorState::UNKNOWN) {
            t.request = DoorAction::UNKNOWN;
            this->host_()->door_action(press);
            return;
        }
        this->host_()->door_action(DoorAction::TOGGLE);
        t.toggle_pending = t.request != DoorAction::UNKNOWN;
        // A timeout, not a direct report: a caller can register what waits for the state first
        this->host_()->ratgdo_->set_timeout(scheduler_ids::TIMEOUT_DRY_CONTACT_STEP, 0,
            [this] { this->report(this->host_()->toggle_.expected); });
    };
#ifdef RATGDO_USE_CLOSING_DELAY
    const bool starts_closing = expected == DoorState::CLOSING
        || (expected == DoorState::UNKNOWN
            && (press == DoorAction::CLOSE || (press == DoorAction::TOGGLE && *this->host_()->ratgdo_->door_state == DoorState::OPEN)));
    if (starts_closing && *this->host_()->ratgdo_->closing_delay > 0) {
        t.delayed_press = true;
        this->host_()->ratgdo_->door_action_delayed = DoorActionDelayed::YES;
        this->host_()->ratgdo_->set_timeout(scheduler_ids::TIMEOUT_DRY_CONTACT_STEP, *this->host_()->ratgdo_->closing_delay * 1000,
            std::move(send));
        return;
    }
#endif
    send();
}

template <typename Host>
void DryContactDoor<Host>::cancel_request()
{
    auto& t = this->host_()->toggle_;
    t.request = DoorAction::UNKNOWN;
    t.toggle_pending = false;
    this->cancel_step();
}

// Cancels a pending step, delayed press or expected-state report
template <typename Host>
void DryContactDoor<Host>::cancel_step()
{
    auto& t = this->host_()->toggle_;
    this->host_()->ratgdo_->cancel_timeout(scheduler_ids::TIMEOUT_DRY_CONTACT_STEP);
    if (t.delayed_press) {
        t.delayed_press = false;
        this->host_()->ratgdo_->door_action_delayed = DoorActionDelayed::NO;
    }
}

template <typename Host>
void DryContactDoor<Host>::on_resolved(DoorState state)
{
    auto& t = this->host_()->toggle_;
    if (state == DoorState::OPENING || state == DoorState::CLOSING) {
        t.last_direction = state;
    }
    if (t.move_ms != 0) {
        // The first state change after the move's press starts its timer, or ends the move. Timed
        // from here, so a closing delay does not shorten it
        const uint32_t since_press = millis() - (t.next_press_ms - ToggleSequence::MIN_PRESS_INTERVAL_MS);
        const bool moving = state == t.expected_move && since_press <= ToggleSequence::MOVE_START_WINDOW_MS;
        const uint32_t move_ms = t.move_ms;
        t.move_ms = 0;
        if (moving) {
            this->host_()->ratgdo_->set_timeout(scheduler_ids::TIMEOUT_MOVE_TO_POSITION, move_ms,
                [this] { this->request(DoorAction::STOP); });
        }
    }
    if (t.request == DoorAction::UNKNOWN) {
        return;
    }
    this->cancel_step();
    if (t.toggle_pending) {
        t.toggle_pending = false;
        if (state != t.expected) {
            ESP_LOGW(TAG, "Expected %s after toggle, door is %s; stopping %s",
                LOG_STR_ARG(DoorState_to_string(t.expected)), LOG_STR_ARG(DoorState_to_string(state)),
                LOG_STR_ARG(DoorAction_to_string(t.request)));
            t.request = DoorAction::UNKNOWN;
            return;
        }
    }
    this->step();
}

template <typename Host>
void DryContactDoor<Host>::move_to_position(float position)
{
    auto* ratgdo = this->host_()->ratgdo_;
    const DoorState state = *ratgdo->door_state;
    if (state != DoorState::OPEN && state != DoorState::CLOSED) {
        ESP_LOGW(TAG, "Door is not fully open or closed, ignoring move to position");
        return;
    }
    const bool opening = state == DoorState::CLOSED;
    const float delta = position - (opening ? 0.0f : 1.0f);
    if ((delta > 0) != opening || delta == 0) {
        ESP_LOGW(TAG, "Target is not away from the limit, ignoring move to position");
        return;
    }
    const DoorState direction = opening ? DoorState::OPENING : DoorState::CLOSING;
    if (this->state_after_toggle(direction) != DoorState::STOPPED) {
        ESP_LOGW(TAG, "Opener does not stop on toggle while %s, ignoring move to position",
            LOG_STR_ARG(DoorState_to_string(direction)));
        return;
    }
    if (static_cast<int32_t>(this->host_()->toggle_.next_press_ms - millis()) > 0) {
        ESP_LOGW(TAG, "Previous press still in progress, ignoring move to position");
        return;
    }
    const float duration = opening ? *ratgdo->opening_duration : *ratgdo->closing_duration;
    if (duration == 0) {
        ESP_LOGW(TAG, "I don't know duration, ignoring move to position");
        return;
    }
    const float move_ms = 1000 * duration * (opening ? delta : -delta);
    if (move_ms < ToggleSequence::MIN_MOVE_MS) {
        ESP_LOGD(TAG, "Door is already at position %.2f", position);
        return;
    }
    ESP_LOGD(TAG, "Moving to position %.2f in %.1fs once the door moves", position, move_ms / 1000);
    this->request(opening ? DoorAction::OPEN : DoorAction::CLOSE);
    auto& t = this->host_()->toggle_;
    t.move_ms = static_cast<uint32_t>(move_ms + 0.5f);
    t.expected_move = direction;
}

// The opener reverses or stops a closing door by itself when the obstruction sensor trips, and
// ignores the sensor while opening
template <typename Host>
void DryContactDoor<Host>::obstructed()
{
    if (!this->toggle_configured() || *this->host_()->ratgdo_->door_state != DoorState::CLOSING) {
        return;
    }
    auto& t = this->host_()->toggle_;
    if (t.request != DoorAction::UNKNOWN) {
        ESP_LOGD(TAG, "Obstruction, dropping %s", LOG_STR_ARG(DoorAction_to_string(t.request)));
        this->cancel_request();
    }
    const DoorState state = t.obstruction_while_closing == DryContactBehavior::STOP ? DoorState::STOPPED : DoorState::OPENING;
    ESP_LOGD(TAG, "Obstruction while closing, door %s", LOG_STR_ARG(DoorState_to_string(state)));
    this->report(state);
}

} // namespace esphome::ratgdo::dry_contact

#endif // RATGDO_DRY_CONTACT_DOOR_IMPL
