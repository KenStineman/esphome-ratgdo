#pragma once

#ifdef PROTOCOL_DRYCONTACT

#include "ratgdo_state.h"

#include <cstdint>
#include <utility>

namespace esphome::ratgdo::dry_contact {

// The toggle sequence of a single-button opener with toggle behavior set (toggle_while_closing),
// kept by Host as toggle_. See TOGGLE SEQUENCE in dry_contact_door_impl.h
struct ToggleSequence {
    static constexpr uint32_t MIN_PRESS_INTERVAL_MS = 600; // a press is held 500 ms
    static constexpr uint8_t MAX_TOGGLES = 4; // the worst case needs 3
    // A move to a position shorter than this is skipped: its stop press could go out before the
    // press that starts the move is released, as for MIN_POSITION_MOVE_MS in ratgdo.cpp
    static constexpr uint32_t MIN_MOVE_MS = 1000;
    // A move to a position whose door has not moved this long after its press is dropped, so a
    // later move from the wall button does not start its timer
    static constexpr uint32_t MOVE_START_WINDOW_MS = 3000;

    uint32_t next_press_ms { 0 };
    uint32_t move_ms { 0 }; // a move to a position waiting for the door to start moving, 0 if none
    DryContactBehavior while_opening { DryContactBehavior::UNSET }; // STOP or REVERSE
    DryContactBehavior while_closing { DryContactBehavior::UNSET }; // STOP or REVERSE
    DryContactBehavior obstruction_while_closing { DryContactBehavior::REVERSE }; // REVERSE or STOP
    DoorAction request { DoorAction::UNKNOWN }; // UNKNOWN when idle
    DoorState expected { DoorState::UNKNOWN }; // what the press on its way leads to
    DoorState last_direction { DoorState::UNKNOWN }; // OPENING or CLOSING
    DoorState expected_move { DoorState::UNKNOWN }; // the direction of a move to a position
    uint8_t toggles { 0 };
    bool toggle_pending { false }; // a toggle of the request went out, its state not yet resolved
    bool delayed_press { false }; // a press waits out the closing delay
};

// The limit switch and door action handling of DryContact, split out so unit tests can build it
// against a fake host instead of ESPHome, as DoorControl is for RATGDOComponent. Host is the class
// that derives from this one (CRTP): DryContact on the device. The state still lives in Host. The
// definitions are in dry_contact_door_impl.h, compiled once in dry_contact.cpp.
template <typename Host>
class DryContactDoor {
public:
    // One button pulse (plus the discrete output of an OPEN or CLOSE, when fitted)
    void door_action(DoorAction action);
    void set_open_limit(bool state);
    void set_close_limit(bool state);
    void send_door_state();
    // Whether an obstruction check (pulses counted over elapsed_ms; awake: the sensor has not read
    // asleep for ASLEEP_SETTLE_MS) is a brief beam break, see dry_contact_door_impl.h
    bool beam_break(uint32_t pulses, uint32_t elapsed_ms, bool awake);
    // Whether OPEN or CLOSE drives an opener input of its own (discrete_controls); otherwise it is
    // a press of the single button, which a stopped opener answers by reversing its last move.
    // The board's discrete outputs are configured either way, so a pin alone does not say
    bool has_output_for(DoorAction action)
    {
        return this->host_()->discrete_controls_
            && ((action == DoorAction::OPEN && this->host_()->discrete_open_pin_ != nullptr)
                || (action == DoorAction::CLOSE && this->host_()->discrete_close_pin_ != nullptr));
    }

    void set_toggle_behavior(DryContactBehavior while_opening, DryContactBehavior while_closing)
    {
        this->host_()->toggle_.while_opening = while_opening;
        this->host_()->toggle_.while_closing = while_closing;
    }
    void set_obstruction_behavior(DryContactBehavior while_closing)
    {
        this->host_()->toggle_.obstruction_while_closing = while_closing;
    }
    // With toggle behavior set, DoorControl hands Open, Close, Stop and Toggle to request()
    bool toggle_configured() const
    {
        return this->host_()->toggle_.while_closing != DryContactBehavior::UNSET;
    }
    void request(DoorAction action);
    // With toggle behavior set, a move starts only from fully open or fully closed, where one press
    // can only move the door toward the target, and ends with a stop press
    void move_to_position(float position);
    // The obstruction sensor tripped
    void obstructed();

protected:
    void report(DoorState state);
    bool request_reached(DoorAction action, DoorState state) const;
    DoorState state_after_toggle(DoorState state) const;
    bool reachable(DoorAction action, DoorState state) const;
    void step();
    void send_press(DoorAction press, DoorState expected);
    void cancel_request();
    void cancel_step();
    void on_resolved(DoorState state);
    static constexpr float BEAM_BREAK_MARGIN = 3; // pulses per check below the learned rate
    static constexpr uint8_t PULSE_AVERAGE_CHECKS = 40; // checks per block average, about 2 s

    Host* host_() { return static_cast<Host*>(this); }
    const Host* host_() const { return static_cast<const Host*>(this); }
};

} // namespace esphome::ratgdo::dry_contact

#endif // PROTOCOL_DRYCONTACT
