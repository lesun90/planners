"""The Rerun viewer layout for a planning run: one view, the log, the cost, the result.

    World      the scene, the abstraction, the planner's tree, the solution path
               and the robots, in 3-D. It shows all the data up to the time cursor,
               so the tree is the tree at that time.
    Log        the planner's glog messages (LOG(INFO), LOG(ERROR)), at their time
    Best cost  anytime planners: the cost of the best solution over time
    Result     the planner's summary

One timeline, "time": seconds since the run started. The tree grows while the
planner runs, then the robots drive along the solution. Scrub or replay it to
read each message with the tree as it was. The entity paths are those of
le_planners/viz/rerun_listener.hpp.

Runs with the Python of the viewer's venv (it has rerun-sdk):
    le_blueprint.py send ADDR APP_ID RECORDING_ID   the layout, to a viewer's SDK port
                                                    (rerun --serve-web), for le_demo's recording
    le_blueprint.py show ADDR RECORDING.rrd         the layout, then the recording

(Not with the .rrd as an argument of rerun --serve-web: then rerun 0.22 refuses
SDK connections, and given an .rbl too, it serves only the start of the .rrd.)
"""

import sys

import rerun as rr
import rerun.blueprint as rrb


def blueprint() -> rrb.Blueprint:
    # Everything up to the cursor: the tree accumulates. Robot poses are
    # transforms, which the viewer always takes at the cursor, so the robots do
    # not leave copies behind.
    up_to_cursor = rrb.VisibleTimeRange("time", start=rrb.TimeRangeBoundary.infinite(),
                                        end=rrb.TimeRangeBoundary.cursor_relative())
    world = rrb.Spatial3DView(name="World", origin="/world", time_ranges=[up_to_cursor],
                              background=[236, 238, 242], line_grid=rrb.archetypes.LineGrid3D(visible=False))
    log = rrb.TextLogView(name="Log", origin="/log")
    result = rrb.TextDocumentView(name="Result", origin="/result")
    # Anytime planners (rrt_star): the best cost over time. Empty for the others.
    cost = rrb.TimeSeriesView(name="Best cost", origin="/progress")
    return rrb.Blueprint(
        rrb.Vertical(world, rrb.Horizontal(log, cost, result, column_shares=[3, 2, 1]), row_shares=[3, 1]),
        rrb.BlueprintPanel(state="collapsed"),
        rrb.SelectionPanel(state="collapsed"),
        rrb.TimePanel(state="expanded"),
    )


def send(addr: str, app_id: str, recording_id: str) -> None:
    # The recording id is le_demo's (LE_RERUN_RECORDING_ID), so the viewer does
    # not list a second, empty recording.
    rec = rr.new_recording(app_id, recording_id=recording_id)
    rr.connect_tcp(addr, recording=rec)
    rr.send_blueprint(blueprint(), make_active=True, make_default=True, recording=rec)
    rr.disconnect(recording=rec)


def show(addr: str, rrd: str) -> None:
    import rerun.dataframe as df
    ids = df.load_recording(rrd)
    rec = rr.new_recording(ids.application_id(), recording_id=ids.recording_id())
    rr.connect_tcp(addr, recording=rec)
    rr.send_blueprint(blueprint(), make_active=True, make_default=True, recording=rec)
    rr.log_file_from_path(rrd, recording=rec)
    rr.disconnect(recording=rec)


if __name__ == "__main__":
    if len(sys.argv) == 5 and sys.argv[1] == "send":
        send(*sys.argv[2:])
    elif len(sys.argv) == 4 and sys.argv[1] == "show":
        show(*sys.argv[2:])
    else:
        sys.exit(__doc__)
