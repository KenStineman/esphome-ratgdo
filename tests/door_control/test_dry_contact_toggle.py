"""Dry contact without an encoder, with toggle behavior set (toggle_while_opening,
toggle_while_closing, obstruction_while_closing): Open, Close and Stop are reached one press of
the single button at a time, and the states the presses lead to are reported as they are sent."""

from __future__ import annotations

import pytest

from .door import Door
from .genie import Genie


def press_times(d: Door, mark: int = 0) -> list[int]:
    return [e.t for e in d.pins(mark) if e.text == "tx 1"]


def opening(d: Door, opening: str = "stop", closing: str = "stop") -> Door:
    """Toggle behavior set; the door left the close limit 3 s ago."""
    return (
        d.durations(10, 10)
        .toggle_behavior(opening, closing)
        .close_limit(True)
        .close_limit(False)
        .wait(3000)
    )


def closing(d: Door, opening: str = "stop", closing: str = "stop") -> Door:
    """Toggle behavior set; the door left the open limit 3 s ago."""
    return (
        d.durations(10, 10)
        .toggle_behavior(opening, closing)
        .open_limit(True)
        .open_limit(False)
        .wait(3000)
    )


# A press that stops the door both ways (Genie screw drive)


def test_close_while_opening_stops_then_reverses(dry: Door) -> None:
    opening(dry)
    m = dry.mark()
    dry.close().wait(2000)
    assert dry.actions(m) == ["TOGGLE", "TOGGLE"], dry.trace(m)
    assert dry.states(m) == ["STOPPED", "CLOSING"], dry.trace(m)
    t = press_times(dry, m)
    assert t[1] - t[0] >= 600, dry.trace(m)


def test_open_while_closing_stops_then_reverses(dry: Door) -> None:
    closing(dry)
    m = dry.mark()
    dry.open().wait(2000)
    assert dry.actions(m) == ["TOGGLE", "TOGGLE"], dry.trace(m)
    assert dry.states(m) == ["STOPPED", "OPENING"], dry.trace(m)


def test_stop_while_closing_is_one_press(dry: Door) -> None:
    closing(dry)
    m = dry.mark()
    dry.stop().wait(2000)
    assert dry.actions(m) == ["TOGGLE"], dry.trace(m)
    assert dry.state == "STOPPED", dry.trace(m)


def test_second_stop_sends_nothing(dry: Door) -> None:
    closing(dry)
    dry.stop().wait(2000)
    m = dry.mark()
    dry.stop().wait(2000)
    assert dry.actions(m) == [], dry.trace(m)


def test_open_after_a_stop_mid_open_takes_three_presses(dry: Door) -> None:
    """A press on a stopped door reverses its last move: closing, stopped, then opening."""
    opening(dry).stop().wait(2000)
    m = dry.mark()
    dry.open().wait(5000)
    assert dry.actions(m) == ["TOGGLE"] * 3, dry.trace(m)
    assert dry.states(m) == ["CLOSING", "STOPPED", "OPENING"], dry.trace(m)


def test_open_at_the_close_limit_is_one_press_reported_by_the_switch(dry: Door) -> None:
    dry.toggle_behavior("stop", "stop").close_limit(True)
    m = dry.mark()
    dry.open().wait(1000)
    assert dry.actions(m) == ["OPEN"], dry.trace(m)
    assert dry.states(m) == [], dry.trace(m)
    dry.close_limit(False)
    assert dry.state == "OPENING"


def test_close_at_the_open_limit_without_obstruction_sensor_is_one_press(
    dry: Door,
) -> None:
    dry.toggle_behavior("stop", "stop").open_limit(True)
    m = dry.mark()
    dry.close().wait(1000)
    assert [p.text for p in dry.pins(m)] == ["tx 1", "tx 0"], dry.trace(m)


def test_stop_between_presses_ends_the_sequence(dry: Door) -> None:
    """Close while opening, then Stop before the second press: the door already reads STOPPED."""
    opening(dry)
    m = dry.mark()
    dry.close().wait(100).stop().wait(2000)
    assert dry.actions(m) == ["TOGGLE"], dry.trace(m)
    assert dry.state == "STOPPED", dry.trace(m)


def test_request_replans_from_a_limit_reached_after_a_press(dry: Door) -> None:
    """Close while opening: the stop press goes out, then the open limit arrives anyway (the door
    was nearly open). The Close goes on from OPEN with one press.
    """
    opening(dry)
    m = dry.mark()
    dry.close().wait(100).open_limit(True).wait(3000)
    assert dry.actions(m) == ["TOGGLE", "CLOSE"], dry.trace(m)
    t = press_times(dry, m)
    assert t[1] - t[0] >= 600, dry.trace(m)


# A press that reverses a closing door


def test_stop_while_closing_reverses_then_stops(dry: Door) -> None:
    closing(dry, "stop", "reverse")
    m = dry.mark()
    dry.stop().wait(2000)
    assert dry.actions(m) == ["TOGGLE", "TOGGLE"], dry.trace(m)
    assert dry.states(m) == ["OPENING", "STOPPED"], dry.trace(m)


def test_open_while_closing_is_one_reversing_press(dry: Door) -> None:
    closing(dry, "stop", "reverse")
    m = dry.mark()
    dry.open().wait(2000)
    assert dry.actions(m) == ["TOGGLE"], dry.trace(m)
    assert dry.state == "OPENING", dry.trace(m)


def test_close_while_opening_on_a_reversing_opener_is_one_press(dry: Door) -> None:
    opening(dry, "reverse", "reverse")
    m = dry.mark()
    dry.close().wait(2000)
    assert dry.actions(m) == ["TOGGLE"], dry.trace(m)
    assert dry.state == "CLOSING", dry.trace(m)


def test_stop_that_toggles_cannot_reach_waits_for_the_limit(dry: Door) -> None:
    """A gate that reverses on every press cannot be stopped mid-travel: Stop waits for a limit."""
    closing(dry, "reverse", "reverse")
    m = dry.mark()
    dry.stop().wait(2000)
    assert dry.actions(m) == [], dry.trace(m)
    assert dry.logs("waiting for the limit", m), dry.trace(m)
    dry.close_limit(True).wait(2000)
    assert dry.actions(m) == [], dry.trace(m)
    assert dry.state == "CLOSED"


# Closing delay: only a press that starts the door closing waits


def test_close_at_the_open_limit_waits_out_the_closing_delay(dry_delay: Door) -> None:
    dry_delay.toggle_behavior("stop", "stop").closing_delay(3).open_limit(True)
    start = dry_delay.now
    m = dry_delay.mark()
    dry_delay.close().wait(2900)
    assert dry_delay.actions(m) == [], dry_delay.trace(m)
    dry_delay.wait(200)
    assert press_times(dry_delay, m) == [start + 3000], dry_delay.trace(m)


def test_close_while_opening_delays_only_the_closing_press(dry_delay: Door) -> None:
    opening(dry_delay).closing_delay(3)
    start = dry_delay.now
    m = dry_delay.mark()
    dry_delay.close().wait(5000)
    t = press_times(dry_delay, m)
    assert len(t) == 2, dry_delay.trace(m)
    assert t[0] == start, dry_delay.trace(m)  # the stop press at once
    assert t[1] - t[0] >= 3000, dry_delay.trace(m)  # the closing press after the delay
    assert dry_delay.state == "CLOSING", dry_delay.trace(m)


def test_stop_while_closing_is_not_delayed(dry_delay: Door) -> None:
    closing(dry_delay).closing_delay(3)
    start = dry_delay.now
    m = dry_delay.mark()
    dry_delay.stop().wait(1000)
    assert press_times(dry_delay, m) == [start], dry_delay.trace(m)


def test_stop_during_the_closing_delay_sends_nothing(dry_delay: Door) -> None:
    dry_delay.toggle_behavior("stop", "stop").closing_delay(3).open_limit(True)
    m = dry_delay.mark()
    dry_delay.close().wait(1000).stop().wait(5000)
    assert dry_delay.actions(m) == [], dry_delay.trace(m)


def test_toggle_during_the_closing_delay_calls_it_off(dry_delay: Door) -> None:
    dry_delay.toggle_behavior("stop", "stop").closing_delay(3).open_limit(True)
    m = dry_delay.mark()
    dry_delay.close().wait(1000).toggle().wait(5000)
    assert dry_delay.actions(m) == [], dry_delay.trace(m)


def test_open_during_the_closing_delay_replans(dry_delay: Door) -> None:
    """Close while opening, then Open while the closing press waits: no closing press goes out."""
    opening(dry_delay).closing_delay(3)
    m = dry_delay.mark()
    dry_delay.close().wait(1000).open().wait(5000)
    assert dry_delay.states(m)[0] == "STOPPED", dry_delay.trace(m)
    assert dry_delay.state == "OPENING", dry_delay.trace(m)


# Toggle


def test_toggle_reports_where_the_press_leads(dry: Door) -> None:
    closing(dry, "stop", "reverse")
    m = dry.mark()
    dry.toggle().wait(100)
    assert dry.actions(m) == ["TOGGLE"], dry.trace(m)
    assert dry.state == "OPENING", dry.trace(m)


def test_toggle_drops_a_request_in_progress(dry: Door) -> None:
    opening(dry)
    m = dry.mark()
    dry.close().wait(100).toggle().wait(3000)
    assert dry.actions(m) == ["TOGGLE", "TOGGLE"], dry.trace(m)
    assert dry.logs("Toggle pressed, dropping CLOSE", m), dry.trace(m)


# Obstruction while closing


def test_obstruction_while_closing_reads_opening(dry: Door) -> None:
    closing(dry)
    m = dry.mark()
    dry.obstructed()
    assert dry.state == "OPENING", dry.trace(m)
    assert dry.actions(m) == [], dry.trace(m)


def test_obstruction_while_closing_stop(dry: Door) -> None:
    closing(dry).obstruction_behavior("stop")
    dry.obstructed()
    assert dry.state == "STOPPED"


def test_obstruction_while_opening_is_ignored(dry: Door) -> None:
    opening(dry)
    dry.obstructed()
    assert dry.state == "OPENING"


def test_obstruction_drops_a_request_in_progress(dry: Door) -> None:
    """A Stop waiting for the limit on a reversing gate ends when the beam reverses the door."""
    closing(dry, "reverse", "reverse").stop().wait(100)
    m = dry.mark()
    dry.obstructed().wait(2000)
    assert dry.logs("Obstruction, dropping STOP", m), dry.trace(m)
    assert dry.state == "OPENING", dry.trace(m)
    dry.open_limit(True).wait(2000)
    assert dry.actions(m) == [], dry.trace(m)


def test_obstruction_without_toggle_behavior_changes_nothing(dry: Door) -> None:
    dry.open_limit(True).open_limit(False).wait(3000)
    dry.obstructed()
    assert dry.state == "CLOSING"


# On a Genie model: where the door physically ends up must match what is reported


def genie(d: Door, at: str, shared_beam: bool) -> Genie:
    d.durations(10, 10).toggle_behavior("stop", "stop")
    return Genie(d, at=at, shared_beam=shared_beam)


@pytest.mark.parametrize("shared_beam", [False, True])
@pytest.mark.parametrize(
    ("at", "first", "then"),
    [
        ("CLOSED", "open", "open"),  # stop mid-open, Open: three presses
        ("CLOSED", "open", "close"),  # stop mid-open, Close: one press
        ("OPEN", "close", "open"),  # stop mid-close, Open: one press
        ("OPEN", "close", "close"),  # stop mid-close, Close: three presses
    ],
)
def test_command_after_a_stop_reaches_its_limit(
    dry: Door, at: str, first: str, then: str, shared_beam: bool
) -> None:
    g = genie(dry, at, shared_beam)
    getattr(dry, first)()
    g.run(4000)
    dry.stop()
    g.run(3000)
    m = dry.mark()
    getattr(dry, then)()
    g.run(15000)
    want = "OPEN" if then == "open" else "CLOSED"
    assert g.physical == want, dry.trace(m)
    assert dry.state == want, dry.trace(m)


@pytest.mark.parametrize("then", ["open", "close"])
def test_command_after_a_stop_with_closing_delay(dry_delay: Door, then: str) -> None:
    g = genie(dry_delay.closing_delay(3), "CLOSED", True)
    dry_delay.open()
    g.run(4000)
    dry_delay.stop()
    g.run(3000)
    m = dry_delay.mark()
    getattr(dry_delay, then)()
    g.run(18000)
    want = "OPEN" if then == "open" else "CLOSED"
    assert g.physical == want, dry_delay.trace(m)
    assert dry_delay.state == want, dry_delay.trace(m)


def test_obstruction_read_during_a_press_is_ignored(dry: Door) -> None:
    """A press holds the button line; on a shared beam line the sensor reads a break."""
    g = genie(dry, "OPEN", True)
    m = dry.mark()
    dry.close()
    g.run(2000)
    assert dry.logs("Obstruction during a press, ignored", m), dry.trace(m)
    assert dry.state == "CLOSING", dry.trace(m)


def test_obstruction_after_the_press_still_reads_opening(dry: Door) -> None:
    g = genie(dry, "OPEN", True)
    dry.close()
    g.run(1000)
    dry.obstructed()
    assert dry.state == "OPENING"


# Move to position: only from a limit, timed from when the door is reported moving


def at_closed(d: Door, opening: str = "stop", closing: str = "stop") -> Door:
    return d.durations(10, 10).toggle_behavior(opening, closing).close_limit(True)


def at_open(d: Door, opening: str = "stop", closing: str = "stop") -> Door:
    return d.durations(10, 10).toggle_behavior(opening, closing).open_limit(True)


def test_move_up_from_closed_is_timed_from_when_the_door_moves(dry: Door) -> None:
    at_closed(dry)
    m = dry.mark()
    dry.position(0.3).wait(1000)  # the opener takes a second to leave the switch
    dry.close_limit(False)
    moved = dry.now
    dry.wait(5000)
    acts = dry.since(m, "action")
    assert [e.text for e in acts] == ["OPEN", "TOGGLE"], dry.trace(m)
    assert acts[1].t - moved == 3000, dry.trace(m)  # 30 % of 10 s
    assert dry.state == "STOPPED", dry.trace(m)
    assert abs(dry.door_position - 0.3) < 0.02, dry.trace(m)


def test_move_down_from_open_waits_out_the_closing_delay(dry_delay: Door) -> None:
    at_open(dry_delay).closing_delay(3)
    start = dry_delay.now
    m = dry_delay.mark()
    dry_delay.position(0.6).wait(3200)
    assert press_times(dry_delay, m) == [start + 3000], dry_delay.trace(m)
    dry_delay.open_limit(False)
    moved = dry_delay.now
    dry_delay.wait(6000)
    acts = dry_delay.since(m, "action")
    assert [e.text for e in acts] == ["CLOSE", "TOGGLE"], dry_delay.trace(m)
    assert acts[1].t - moved == 4000, dry_delay.trace(m)  # 40 % of 10 s
    assert abs(dry_delay.door_position - 0.6) < 0.02, dry_delay.trace(m)


def test_move_from_mid_travel_is_refused(dry: Door) -> None:
    opening(dry).stop().wait(2000)
    m = dry.mark()
    dry.position(0.8).wait(5000)
    assert dry.actions(m) == [], dry.trace(m)
    assert dry.logs("not fully open or closed", m), dry.trace(m)


def test_move_toward_the_limit_it_is_at_is_refused(dry: Door) -> None:
    at_open(dry)
    m = dry.mark()
    dry.position(1.0).wait(2000)
    assert dry.actions(m) == [], dry.trace(m)


def test_move_down_on_an_opener_that_reverses_while_closing_is_refused(
    dry: Door,
) -> None:
    """The stop press would reverse the door instead of stopping it."""
    at_open(dry, "stop", "reverse")
    m = dry.mark()
    dry.position(0.5).wait(2000)
    assert dry.actions(m) == [], dry.trace(m)
    assert dry.logs("does not stop on toggle while CLOSING", m), dry.trace(m)


def test_move_right_after_a_press_is_refused(dry: Door) -> None:
    at_closed(dry).toggle()
    m = dry.mark()
    dry.wait(100).position(0.5).wait(100)
    assert dry.logs("Previous press still in progress", m), dry.trace(m)


def test_move_without_durations_is_refused(dry: Door) -> None:
    dry.toggle_behavior("stop", "stop").close_limit(True)
    m = dry.mark()
    dry.position(0.5).wait(2000)
    assert dry.actions(m) == [], dry.trace(m)
    assert dry.logs("I don't know duration", m), dry.trace(m)


def test_move_too_short_for_its_stop_is_skipped(dry: Door) -> None:
    at_closed(dry)
    m = dry.mark()
    dry.position(0.05).wait(2000)  # 500 ms of travel
    assert dry.actions(m) == [], dry.trace(m)


def test_command_before_the_door_moves_ends_the_move(dry: Door) -> None:
    at_closed(dry)
    m = dry.mark()
    dry.position(0.3).wait(200).toggle().wait(1000)
    dry.close_limit(False).wait(5000)
    assert "STOPPED" not in dry.states(m), dry.trace(m)
    assert not dry.timer_pending("move_to_position"), dry.trace(m)


def test_obstruction_during_a_move_down_cancels_its_stop(dry: Door) -> None:
    """The opener reverses by itself; the move's stop press must not stop the reversing door."""
    at_open(dry)
    m = dry.mark()
    dry.position(0.4).wait(1000).open_limit(False).wait(2000)
    dry.obstructed().wait(6000)
    assert dry.actions(m) == ["CLOSE"], dry.trace(m)
    assert dry.state == "OPENING", dry.trace(m)


def test_move_whose_press_the_opener_ignored_is_dropped(dry: Door) -> None:
    """The door did not move after the press; a wall button opens it a minute later. No stop
    press may go out then.
    """
    at_closed(dry)
    m = dry.mark()
    dry.position(0.3).wait(60000).close_limit(False).wait(10000)
    assert dry.actions(m) == ["OPEN"], dry.trace(m)


@pytest.mark.parametrize(("at", "target"), [("OPEN", 0.6), ("CLOSED", 0.3)])
def test_move_on_a_genie_with_shared_beam_stops_at_the_target(
    dry: Door, at: str, target: float
) -> None:
    g = genie(dry, at, True)
    m = dry.mark()
    dry.position(target)
    g.run(12000)
    assert g.physical == "STOPPED", dry.trace(m)
    assert dry.state == "STOPPED", dry.trace(m)
    assert abs(g.pos - target) < 0.05, dry.trace(m)
    assert abs(dry.door_position - g.pos) < 0.05, dry.trace(m)
