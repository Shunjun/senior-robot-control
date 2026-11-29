"""The action is a fixed host window; learning compares relative scan positions."""

from learning_test_support import begin_action, learning_runs, startup_for  # noqa: F401
from senior_perception.self_learning import SelfReturnModel
from test_startup_learning import side_observation
from test_startup_learning_feasibility import BOUNDARY


def test_fixed_three_seconds_never_waits_for_exact_displacement(tmp_path):
    owner = startup_for(tmp_path / "timed")
    begin_action(owner, 100.0)
    owner.advance(0.0, now=102.9, stationary=False)
    assert owner.velocity == 0.05
    owner.advance(0.0, now=103.0, stationary=False)
    assert owner.velocity == 0 and owner.state == "braking"
    assert owner.started == 100.0 and owner.deadline == 103.0
    owner.advance(0.0, now=1000.0, stationary=True)
    assert owner.velocity == 0 and owner.state != "completed"
    assert owner.session.record.action.consumed


def test_unstarted_wait_times_out_without_consuming_or_reopening_action(tmp_path):
    owner = startup_for(tmp_path / "waiting")
    owner.state = "moving"
    for t in (0.0, 10.0, 29.999):
        owner.advance(0.0, now=t, stationary=True)
        owner.hold_motion("learning_front_occluded")
        assert owner.active
    assert owner.started is None and not owner.session.record.action.consumed
    owner.advance(0.0, now=30.0, stationary=True)
    assert owner.state == "interrupted" and owner.reason == "learning_start_timeout"
    assert owner.velocity == 0 and not owner.prepare_action()
    for t in (30.1, 1000.0):
        owner.advance(0.0, now=t, stationary=True)
        assert owner.velocity == 0 and not owner.prepare_action()
    assert owner.started is None and owner.deadline is None
    assert not owner.session.record.action.consumed
    assert owner.session.record.phase == "failed"


def test_brief_reverse_feedback_does_not_repeat_or_extend_collection(tmp_path):
    owner = startup_for(tmp_path / "turn")
    begin_action(owner, 10.0)
    for i in range(1, 20):
        wheel = -0.02 if i == 8 else 0.05
        owner.advance(wheel, now=10 + i * 0.1, stationary=False)
    assert owner.active and owner.state == "moving"
    assert owner.started == 10.0 and owner.deadline == 13.0


def test_same_run_reconstruction_does_not_replay_consumed_window(tmp_path):
    path = tmp_path / "resume"
    first = startup_for(path)
    begin_action(first, 10.0)
    first.session.close()
    restored = startup_for(path)
    restored.advance(0.0, now=10.5, stationary=True)
    assert restored.velocity == 0 and restored.motion_withdrawn
    assert not restored.prepare_action()


def test_reliable_unmoved_record_can_continue_first_learning(tmp_path):
    path = tmp_path / "unmoved"
    first = startup_for(path)
    first.session.close()
    restored = startup_for(path)
    restored.advance(0.0, now=10.0, stationary=True)
    assert restored.state == "moving"
    restored.state = "moving"
    assert restored.prepare_action()


def test_real_monotonic_regression_still_stops_action(tmp_path):
    owner = startup_for(tmp_path / "regression")
    begin_action(owner, 10.0)
    owner.advance(0.0, now=9.0, stationary=True)
    assert owner.velocity == 0 and owner.reason == "learning_monotonic_clock_regressed"


def test_stable_attachment_classifies_without_displacement_or_turn_proof():
    model = SelfReturnModel(BOUNDARY)
    assert model.learn_samples((side_observation(0.15),) * 5) == 1


def test_completed_result_restores_same_run_without_replaying_action(tmp_path):
    from learning_test_support import geometry, save_completed

    path = tmp_path / "completed"
    first = startup_for(path)
    first.session.geometry(geometry(BOUNDARY))
    save_completed(first.session.run, ((0.0, 0.15),))
    first.session.close()
    restored = startup_for(path)
    restored.advance(0.0, now=100.0, stationary=True)
    assert restored.state == "completed" and restored.velocity == 0
    assert restored.session.view.catalog.points == ((0.0, 0.15),)
    assert not restored.prepare_action()


def test_single_interior_echo_is_not_lost_by_external_point_subsampling():
    model = SelfReturnModel(BOUNDARY)
    assert model.learn_samples((side_observation(0.15),) * 5) == 1
