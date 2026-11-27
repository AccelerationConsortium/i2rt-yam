"""Shared pytest configuration: the opt-in hardware flag scheme (docs/dev/TEST_PLAN.md section 5).

Principle 0.1: nothing moves by accident. Every test that touches hardware is
opt-in behind an explicit flag, and the flags are layered so each one unlocks
strictly more physical risk. The default ``pytest`` run touches no motors, on
any platform.

Markers (declared in ``pyproject.toml``) map to flags as follows:

=================== ==============================================
marker              required flags
=================== ==============================================
hardware            --robot
motion              --robot --allow-motion
gripper_actuation   --robot --gripper-actuation
torque_release      --robot --torque-release
macos_can           --macos-can
=================== ==============================================

``motion``, ``gripper_actuation``, and ``torque_release`` all imply
``hardware``: they actuate the physical arm, so ``--robot`` alone is never
enough and the extra flag alone is never enough either. ``macos_can`` needs a
CAN adapter but not necessarily an arm, so it is gated on its own flag only.
"""

import pytest

# marker name -> (required --flags, what enabling them permits)
_HARDWARE_MARKERS: dict[str, tuple[tuple[str, ...], str]] = {
    "hardware": (("--robot",), "connecting to a physical YAM arm"),
    "motion": (("--robot", "--allow-motion"), "moving the physical arm"),
    "gripper_actuation": (("--robot", "--gripper-actuation"), "actuating the gripper"),
    "torque_release": (("--robot", "--torque-release"), "releasing torque (the arm will fall)"),
    "macos_can": (("--macos-can",), "driving a gs_usb CAN adapter"),
}


def pytest_addoption(parser: pytest.Parser) -> None:
    group = parser.getgroup("yam hardware", "opt-in flags for tests that touch the physical YAM arm")
    group.addoption(
        "--robot",
        action="store_true",
        default=False,
        help="Run tests that connect to a physical YAM arm over CAN (read-only: no motion).",
    )
    group.addoption(
        "--allow-motion",
        action="store_true",
        default=False,
        help="Also run tests that MOVE the arm (small bounded joint moves). Requires --robot.",
    )
    group.addoption(
        "--gripper-actuation",
        action="store_true",
        default=False,
        help="Also run tests that open/close the gripper. Requires --robot.",
    )
    group.addoption(
        "--torque-release",
        action="store_true",
        default=False,
        help=(
            "Also run EmergencyStop/Recover tests that release joint torque. "
            "THE ARM WILL FALL under gravity: cradle it first. Requires --robot."
        ),
    )
    group.addoption(
        "--macos-can",
        action="store_true",
        default=False,
        help="Run gs_usb CAN backend validation tests (needs a candleLight/CANable adapter attached).",
    )


def pytest_collection_modifyitems(config: pytest.Config, items: list[pytest.Item]) -> None:
    """Skip hardware-marked tests unless every flag they require was passed.

    The skip reason names the missing flag(s) so the operator knows exactly
    what to type — and therefore exactly what physical risk they are accepting.
    """
    for item in items:
        # Check EVERY marker on the item, not just the first match. A test
        # carrying both `hardware` and `torque_release` must satisfy both, or
        # the more dangerous marker's flag is never checked and the test runs
        # under the weaker permission.
        missing: list[str] = []
        permits: list[str] = []
        for marker, (required_flags, permitted) in _HARDWARE_MARKERS.items():
            if item.get_closest_marker(marker) is None:
                continue
            absent = [flag for flag in required_flags if not config.getoption(flag)]
            if absent:
                missing.extend(flag for flag in absent if flag not in missing)
                permits.append(permitted)
        if missing:
            reason = f"needs {' '.join(sorted(missing))} ({'; '.join(permits)})"
            item.add_marker(pytest.mark.skip(reason=reason))


def pytest_configure(config):
    """Quiet the CDK's DEBUG feature-registration dumps, which are megabytes per boot."""
    import logging

    logging.getLogger("unitelabs").setLevel(logging.WARNING)
    logging.getLogger("sila").setLevel(logging.WARNING)
