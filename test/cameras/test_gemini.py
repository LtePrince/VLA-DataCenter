import sys
from unittest.mock import Mock, call

from vla_datacenter.inputs.cameras import gemini


def test_gemini_requests_synchronized_30hz(monkeypatch):
    sdk = Mock()
    monkeypatch.setitem(sys.modules, "pyorbbecsdk", sdk)
    ctx = Mock()
    monkeypatch.setattr(gemini, "_context", lambda _: ctx)
    devices = ctx.query_devices()
    devices.get_count.return_value = 1
    device = devices.get_device_by_index(0)
    device.get_device_info().get_name.return_value = "Gemini 2"

    pipe = sdk.Pipeline.return_value
    colors = pipe.get_stream_profile_list.return_value
    color = colors.get_video_stream_profile.return_value
    modes = pipe.get_d2c_depth_profile_list.return_value
    modes.get_count.return_value = 2
    profiles = [Mock(), Mock()]
    modes.get_stream_profile_by_index.side_effect = profiles
    for profile, fps in zip(profiles, (15, 30), strict=True):
        depth = profile.as_video_stream_profile()
        depth.get_fps.return_value = fps
        depth.get_format.return_value = sdk.OBFormat.Y16
        depth.get_width.return_value = 640

    depth_30 = profiles[1].as_video_stream_profile()
    camera = gemini.GeminiCamera()
    camera.open()
    camera.close()
    colors.get_video_stream_profile.assert_called_once_with(
        640, 360, sdk.OBFormat.YUYV, 30
    )
    pipe.get_d2c_depth_profile_list.assert_called_once_with(
        color, sdk.OBAlignMode.HW_MODE
    )
    config = sdk.Config.return_value
    assert config.enable_stream.call_args_list == [call(color), call(depth_30)]
    config.set_align_mode.assert_called_once_with(sdk.OBAlignMode.HW_MODE)
    pipe.enable_frame_sync.assert_called_once_with()
    pipe.start.assert_called_once_with(config)
