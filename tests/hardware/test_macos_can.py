"""Tier 6: the macOS gs_usb CAN backend. Requires ``--macos-can``.

The AC fork's macOS support (docs/i2rt_integration.md) is one commit with no field history.
Each defect it fixes presents identically as "the motors are dead", so a
working read is the only way to tell the backend apart from broken hardware:

* an unfiltered transmit echo is consumed *in place of* the motor's reply, so
  every exchange exhausts its retries;
* a reset on open re-enumerates the device and invalidates the libusb handle,
  after which the adapter reports success and moves no frames.

These need a CAN adapter. Most need an arm on the bus as well; those are marked
``hardware`` too so ``--robot`` is also required.
"""

import sys

import pytest

from unitelabs.i2rt_yam import io

pytestmark = pytest.mark.macos_can


def _require_darwin() -> None:
    if sys.platform != "darwin":
        pytest.skip("The gs_usb backend is only selected on macOS.")


class TestBackendSelection:
    def test_socketcan_is_swapped_for_gs_usb_on_darwin(self):
        """The substitution that makes macOS work at all."""
        _require_darwin()
        import inspect

        from i2rt.motor_drivers.can_backend import open_can_bus

        source = inspect.getsource(open_can_bus)
        assert 'sys.platform == "darwin"' in source
        assert "gs_usb" in source

    def test_gs_usb_dependencies_are_importable(self):
        """i2rt imports these but does not declare them; we do (docs/i2rt_integration.md)."""
        _require_darwin()
        pytest.importorskip("usb.core", reason="pyusb missing -- `brew install libusb` and reinstall extras")
        pytest.importorskip("gs_usb", reason="gs_usb missing")

    def test_channel_name_maps_to_an_adapter_index(self):
        """`can0` must keep working unchanged even though gs_usb enumerates by index."""
        _require_darwin()
        from i2rt.motor_drivers.can_backend import _channel_to_index

        assert _channel_to_index("can0") == 0
        assert _channel_to_index("can1") == 1
        assert _channel_to_index(2) == 2


@pytest.mark.hardware
class TestFramesActuallyMove:
    async def test_echo_filtering_lets_replies_through(self, arm, record_property):
        """Without the echo filter this cannot pass: the reply never arrives.

        A successful state read IS the assertion -- the transmit echo would
        otherwise be consumed in place of the motor's answer.
        """
        _require_darwin()
        state = await arm.get_state()
        record_property("gs_usb_first_read", list(state.joints))
        assert len(state.joints) == io.N_ARM_JOINTS

    async def test_sustained_traffic_stays_healthy(self, arm):
        """Bit timing wrong for this adapter's clock shows up as errors under load."""
        _require_darwin()
        for _ in range(200):
            await arm.get_state()
        assert arm.machine_state() is not io.MachineState.ERROR

    async def test_reopen_without_replug(self, hardware_config, record_property):
        """The no-reset shim: a second open in one process must still move frames.

        Without it the adapter re-enumerates, the libusb handle goes stale, and
        the device reports success while moving nothing until physically
        replugged.
        """
        _require_darwin()
        first = await io.RobotProxy.create(hardware_config)
        try:
            initial = await first.get_state()
        finally:
            await first.close()

        second = await io.RobotProxy.create(hardware_config)
        try:
            reopened = await second.get_state()
            record_property(
                "reopen_delta_rad", [abs(a - b) for a, b in zip(initial.joints, reopened.joints, strict=True)]
            )
            assert len(reopened.joints) == io.N_ARM_JOINTS
        finally:
            await second.close()

    async def test_linux_parity_is_recorded(self, arm, record_property):
        """Records what the same reads produce here, for comparison against a Linux run.

        The backend swap is only transparent if both platforms agree; this test
        captures one half of that comparison for the acceptance record.
        """
        _require_darwin()
        identity = await arm.get_identity()
        state = await arm.get_state()
        record_property("platform", sys.platform)
        record_property("arm_type", identity.arm_type)
        record_property("dof", identity.degrees_of_freedom)
        record_property("joints", list(state.joints))
        assert identity.is_simulated is False
