"""驱动单元测试：全部使用 FakeCArm，不接硬件。"""

from __future__ import annotations

import math
import time

import pytest
from forge_msgs import JointCommand

from robots_cvte_a3t.config import DriverConfig
from robots_cvte_a3t.constants import ALL_JOINTS, ARM_JOINTS, HOME, JOINT_LIMITS, SAFE_LIMITS
from robots_cvte_a3t.driver import CvteA3tDriver
from robots_cvte_a3t.fake import FakeCArm

ALLOWED_CALLS = {"connect", "disconnect", "track_joint", "set_eeff", "set_control_mode", "task_stop"}
# 2026-11-26 第 8 项测前 103 的实际停放姿态（deg）：J2=102.9° 超出现场安全范围 75–95°
REST_103_DEG = (-7.635, 102.885, -70.214, 43.572, -5.853, -17.502)


def make(
    role: str = "follower",
    control_mode: str = "keep",
    worker: bool = False,
    safe_limits="site",
    joints: list[float] | None = None,
    **kwargs,
):
    fake = FakeCArm(role=role, joints=joints)
    for key, value in kwargs.items():
        setattr(fake, key, value)
    driver = CvteA3tDriver(
        DriverConfig(ip="fake", role=role, control_mode=control_mode, rate_hz=100.0, safe_limits=safe_limits),
        sdk_factory=lambda ip: fake,
        start_worker=worker,
    )
    driver.connect()
    return driver, fake


def deg(value: float) -> float:
    return math.radians(value)


def cmd(**values: float) -> JointCommand:
    return JointCommand(name=list(values), mode="position", position=list(values.values()))


def test_connect_holds_current_pose_and_reports_state():
    driver, fake = make()
    assert driver.current_target == pytest.approx(list(HOME))
    state = driver.get_state()
    assert state.name == list(ALL_JOINTS)
    assert state.position[:6] == pytest.approx(list(HOME))
    assert len(state.velocity) == len(state.effort) == 7
    driver.disconnect()


def test_master_gripper_negative_reading_clamped_to_zero():
    driver, fake = make(role="master")
    assert fake.gripper < 0
    assert driver.get_state().position[-1] == 0.0
    driver.disconnect()


def test_sparse_command_only_updates_listed_joints():
    driver, _ = make()
    before = driver.current_target
    driver.set_command(cmd(joint3=before[2] - 0.1))
    after = driver.current_target
    assert after[2] == pytest.approx(before[2] - 0.1)
    for index in (0, 1, 3, 4, 5):
        assert after[index] == before[index]
    driver.disconnect()


def test_default_site_safe_limits_clip_commands():
    driver, _ = make()
    driver.set_command(cmd(joint1=1.0, joint2=deg(120), joint3=0.0))
    target = driver.current_target
    assert target[0] == pytest.approx(SAFE_LIMITS["joint1"][1])
    assert target[1] == pytest.approx(SAFE_LIMITS["joint2"][1])
    assert target[2] == pytest.approx(SAFE_LIMITS["joint3"][1])
    assert driver.stats["clipped"] == 1
    driver.disconnect()


def test_effective_limits_are_controller_margin_intersect_safe():
    driver, _ = make()
    specs = driver.specs
    for name in ARM_JOINTS:
        lo = max(JOINT_LIMITS[name][0] + driver.config.limit_margin, SAFE_LIMITS[name][0])
        hi = min(JOINT_LIMITS[name][1] - driver.config.limit_margin, SAFE_LIMITS[name][1])
        assert (specs[name].min_position, specs[name].max_position) == pytest.approx((lo, hi))
    assert driver.outside_safe == []
    driver.disconnect()


def test_controller_option_clips_only_to_controller_margin():
    driver, _ = make(safe_limits="controller")
    driver.set_command(cmd(joint1=10.0, gripper=1.0))
    target = driver.current_target
    assert target[0] == pytest.approx(JOINT_LIMITS["joint1"][1] - driver.config.limit_margin)
    assert driver.stats["clipped"] == 1
    driver.step(0.01)
    driver.disconnect()


def test_custom_safe_limits_override_listed_joints_only():
    driver, _ = make(safe_limits={"joint1": [-10, 10]})
    driver.set_command(cmd(joint1=1.0, joint2=deg(120)))
    target = driver.current_target
    assert target[0] == pytest.approx(deg(10))
    assert target[1] == pytest.approx(SAFE_LIMITS["joint2"][1])
    driver.disconnect()


def test_safe_limits_without_overlap_refuse_to_connect():
    fake = FakeCArm()
    driver = CvteA3tDriver(
        DriverConfig(ip="fake", safe_limits={"joint4": [88, 89.5]}), sdk_factory=lambda ip: fake, start_worker=False
    )
    with pytest.raises(ValueError, match="没有交集"):
        driver.connect()
    assert fake.called("disconnect")
    assert fake.called("track_joint") == []


def test_start_outside_safe_range_is_never_pulled_back():
    rest = [deg(v) for v in REST_103_DEG]
    driver, fake = make(joints=rest)
    assert driver.outside_safe == ["joint2"]
    # 没有命令：保持原位
    for _ in range(3):
        driver.step(0.02)
    assert driver.last_command == pytest.approx(rest)
    # 与当前姿态相同的命令（例如主臂停在同一姿态）：不会被裁到 95°
    driver.set_command(cmd(**dict(zip(ARM_JOINTS, rest))))
    assert driver.current_target[1] == pytest.approx(rest[1])
    # 继续往外：保持在当前目标
    driver.set_command(cmd(joint2=deg(110)))
    assert driver.current_target[1] == pytest.approx(rest[1])
    # 朝范围内：接受，范围外一侧的边界随之收紧
    driver.set_command(cmd(joint2=deg(100)))
    assert driver.current_target[1] == pytest.approx(deg(100))
    driver.set_command(cmd(joint2=deg(102)))
    assert driver.current_target[1] == pytest.approx(deg(100))
    # 回到范围内后恢复正常裁剪
    driver.set_command(cmd(joint2=deg(90)))
    assert driver.outside_safe == []
    driver.set_command(cmd(joint2=deg(100)))
    assert driver.current_target[1] == pytest.approx(SAFE_LIMITS["joint2"][1])
    driver.disconnect()


def test_gripper_clipped_to_controller_range():
    driver, fake = make()
    driver.set_command(cmd(gripper=0.5))
    driver.step(0.01)
    _, eeff = fake.called("track_joint")[-1]
    assert eeff == pytest.approx(0.077)
    driver.disconnect()


@pytest.mark.parametrize("bad", [math.nan, math.inf, -math.inf])
def test_non_finite_command_rejected(bad):
    driver, _ = make()
    before = driver.current_target
    driver.set_command(cmd(joint2=bad, joint3=0.0))
    assert driver.current_target == before
    assert driver.stats["rejected"] == 1
    driver.disconnect()


def test_large_jump_is_approached_slowly_then_followed():
    driver, fake = make()
    dt = 0.02
    start = driver.last_command[0]
    driver.set_command(cmd(joint1=start + 0.4))  # 0.4 rad > approach_trigger，且在安全范围 ±30° 内
    first = driver.step(dt)
    assert first[0] - start == pytest.approx(driver.config.approach_speed * dt)
    for _ in range(200):
        driver.step(dt)
    assert driver.last_command[0] == pytest.approx(start + 0.4)
    # 收敛后小幅变化按正常速度跟随
    driver.set_command(cmd(joint1=start + 0.45))
    nxt = driver.step(dt)
    assert nxt[0] - (start + 0.4) == pytest.approx(min(0.05, driver.config.max_joint_speed * dt))
    driver.disconnect()


def test_default_reapproaches_on_later_jump():
    driver, _ = make()
    dt = 0.02
    start = driver.last_command[0]
    driver.set_command(cmd(joint1=start + 0.4))
    for _ in range(300):
        driver.step(dt)
    driver.set_command(cmd(joint1=start - 0.1))  # 再跳 0.5 rad：默认重新慢速逼近
    nxt = driver.step(dt)
    assert (start + 0.4) - nxt[0] == pytest.approx(driver.config.approach_speed * dt)
    driver.disconnect()


def test_approach_once_only_slows_the_startup_alignment():
    fake = FakeCArm()
    driver = CvteA3tDriver(
        DriverConfig(ip="fake", rate_hz=100.0, approach_once=True, max_joint_speed=3.0),
        sdk_factory=lambda ip: fake,
        start_worker=False,
    )
    driver.connect()
    dt = 0.02
    start = driver.last_command[0]
    driver.set_command(cmd(joint1=start + 0.4))  # 启动时与主臂差 0.4 rad：慢速对齐
    first = driver.step(dt)
    assert first[0] - start == pytest.approx(driver.config.approach_speed * dt)
    for _ in range(300):
        driver.step(dt)
    assert driver.last_command[0] == pytest.approx(start + 0.4)
    driver.set_command(cmd(joint1=start - 0.1))  # 对齐后再跳 0.5 rad：按 max_joint_speed 跟随
    nxt = driver.step(dt)
    assert (start + 0.4) - nxt[0] == pytest.approx(driver.config.max_joint_speed * dt)
    driver.disconnect()


def test_approach_once_skips_alignment_when_first_command_is_close():
    fake = FakeCArm()
    driver = CvteA3tDriver(
        DriverConfig(ip="fake", rate_hz=100.0, approach_once=True), sdk_factory=lambda ip: fake, start_worker=False
    )
    driver.connect()
    dt = 0.02
    start = driver.last_command[0]
    driver.set_command(cmd(joint1=start + 0.01))  # 第一条命令就在附近：直接对齐
    driver.step(dt)
    driver.set_command(cmd(joint1=start + 0.41))  # 之后的大跳也不再慢速逼近
    nxt = driver.step(dt)
    assert nxt[0] - (start + 0.01) == pytest.approx(driver.config.max_joint_speed * dt)
    driver.disconnect()


def test_every_cycle_streams_track_joint():
    driver, fake = make()
    for _ in range(3):
        driver.step(0.02)
    assert len(fake.called("track_joint")) == 3
    driver.disconnect()


def test_master_is_read_only():
    driver, fake = make(role="master")
    driver.set_command(cmd(joint1=0.3))
    assert fake.called("track_joint") == []
    assert fake.called("set_control_mode") == []
    driver.disconnect()
    assert fake.called("task_stop") == []


def test_master_teach_mode_switches_to_drag_and_restores():
    driver, fake = make(role="master", control_mode="teach", fsm="POSITION")
    assert fake.called("set_control_mode") == [(3,)]
    assert fake.fsm == "CURRENT"  # 拖动模式下控制器显示 CURRENT
    driver.set_command(cmd(joint1=0.3))
    assert fake.called("track_joint") == []  # 主臂仍然不收运动命令
    assert driver.get_state().name == list(ALL_JOINTS)
    driver.disconnect()
    assert fake.called("set_control_mode")[-1] == (1,)
    assert fake.fsm == "POSITION"


def test_master_teach_leaves_mode_alone_when_already_dragging():
    driver, fake = make(role="master", control_mode="teach", fsm="CURRENT")
    driver.disconnect()
    assert fake.called("set_control_mode") == []


def test_master_teach_refuses_when_not_enabled():
    with pytest.raises(RuntimeError, match="不会自动使能"):
        make(role="master", control_mode="teach", fsm="IDLE")


def test_keep_mode_never_touches_controller_mode():
    driver, fake = make()
    driver.disconnect()
    assert fake.called("set_control_mode") == []
    assert fake.called("task_stop") == []


def test_mit_mode_switches_and_restores_and_uses_eeff_for_gripper():
    driver, fake = make(control_mode="mit")
    assert fake.called("set_control_mode") == [(2,)]
    driver.set_command(cmd(gripper=0.03))
    driver.step(0.02)
    _, eeff = fake.called("track_joint")[-1]
    assert eeff == -1.0
    assert fake.called("set_eeff")[-1][0] == [0.03]
    driver.disconnect()
    assert fake.called("set_control_mode")[-1] == (1,)
    assert fake.fsm == "POSITION"


def test_refuses_when_servo_disabled():
    with pytest.raises(RuntimeError, match="伺服未使能"):
        make(servo=0)


def test_refuses_when_controller_reports_error():
    with pytest.raises(RuntimeError, match="控制器报错"):
        make(state=3)


def test_never_calls_anything_outside_whitelist():
    driver, fake = make(control_mode="mit")
    driver.set_command(cmd(joint2=1.6, gripper=0.02))
    for _ in range(5):
        driver.step(0.02)
    driver.disconnect()
    assert {name for name, _ in fake.calls} <= ALLOWED_CALLS


def test_background_worker_streams_and_stops():
    driver, fake = make(worker=True)
    time.sleep(0.15)
    count = len(fake.called("track_joint"))
    assert count >= 5
    driver.disconnect()
    time.sleep(0.05)
    assert len(fake.called("track_joint")) == count or len(fake.called("track_joint")) == count + 1


def test_joint_order_matches_constants():
    driver, _ = make()
    assert driver.joint_order == list(ARM_JOINTS) + ["gripper"]
    driver.disconnect()
