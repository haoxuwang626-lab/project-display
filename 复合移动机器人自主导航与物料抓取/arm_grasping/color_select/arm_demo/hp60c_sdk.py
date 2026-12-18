from __future__ import annotations

import ctypes
import os
import subprocess
import time
from dataclasses import dataclass
from pathlib import Path

import numpy as np


WIN_BUFF_SIZE = 2048

AS_LISTENNER_TYPE_USB = 0
AS_CAMERA_ATTR_WIN_USB = 1

DEPTH_IMG_FLG = 0x00000001
RGB_IMG_FLG = 0x00000002

AS_MEDIA_TYPE_DEPTH = 0
AS_MEDIA_TYPE_RGB = 1

HP60C_VID = 0x3482
HP60C_PID = 0x6723


@dataclass(frozen=True)
class Hp60cFrameSet:
    rgb_bgr: np.ndarray
    depth: np.ndarray | None


class Hp60cSdkError(RuntimeError):
    pass


class AS_USB_DEV_ATTR_S(ctypes.Structure):
    _fields_ = [
        ("vid", ctypes.c_int),
        ("pid", ctypes.c_int),
        ("serial", ctypes.c_char * 64),
        ("bnum", ctypes.c_int),
        ("dnum", ctypes.c_int),
        ("port_number", ctypes.c_int),
        ("port_numbers", ctypes.c_char * 64),
    ]


class AS_NETWORK_DEV_ATTR_S(ctypes.Structure):
    _fields_ = [
        ("ip_addr", ctypes.c_char * 64),
        ("port", ctypes.c_int),
        ("model", ctypes.c_int),
    ]


class AS_USB_WIN_DEV_ATTR_S(ctypes.Structure):
    _fields_ = [
        ("vid", ctypes.c_int),
        ("pid", ctypes.c_int),
        ("deviceID", ctypes.c_int),
        ("symbol_link", ctypes.c_char * WIN_BUFF_SIZE),
        ("location_path", ctypes.c_char * WIN_BUFF_SIZE),
        ("serialPort", ctypes.c_char * WIN_BUFF_SIZE),
    ]


class AS_CAM_ATTR_UNION(ctypes.Union):
    _fields_ = [
        ("usbAttrs", AS_USB_DEV_ATTR_S),
        ("netAttrs", AS_NETWORK_DEV_ATTR_S),
        ("winAttrs", AS_USB_WIN_DEV_ATTR_S),
    ]


class AS_CAM_ATTR_S(ctypes.Structure):
    _fields_ = [
        ("type", ctypes.c_int),
        ("attr", AS_CAM_ATTR_UNION),
    ]


class AS_STREAM_Param_s(ctypes.Structure):
    _fields_ = [
        ("width", ctypes.c_int),
        ("height", ctypes.c_int),
        ("fps", ctypes.c_int),
    ]


class AS_Frame_s(ctypes.Structure):
    _fields_ = [
        ("type", ctypes.c_int),
        ("width", ctypes.c_uint),
        ("height", ctypes.c_uint),
        ("data", ctypes.c_void_p),
        ("size", ctypes.c_uint),
        ("bufferSize", ctypes.c_uint),
        ("frameId", ctypes.c_uint),
        ("ts", ctypes.c_ulonglong),
    ]


class AS_SDK_Data_s(ctypes.Structure):
    _fields_ = [
        ("depthImg", AS_Frame_s),
        ("rgbImg", AS_Frame_s),
        ("irImg", AS_Frame_s),
        ("pointCloud", AS_Frame_s),
        ("yuyvImg", AS_Frame_s),
        ("peakImg", AS_Frame_s),
        ("mjpegImg", AS_Frame_s),
        ("pointCloud2", ctypes.c_byte * 24),
    ]


STREAM_CALLBACK = ctypes.CFUNCTYPE(None, ctypes.c_void_p, ctypes.POINTER(AS_SDK_Data_s), ctypes.c_void_p)


class AS_CAM_Stream_Cb_s(ctypes.Structure):
    _fields_ = [
        ("callback", STREAM_CALLBACK),
        ("privateData", ctypes.c_void_p),
    ]


LISTENER_CALLBACK = ctypes.CFUNCTYPE(None, ctypes.POINTER(AS_CAM_ATTR_S), ctypes.c_void_p)


class AS_LISTENER_CALLBACK_S(ctypes.Structure):
    _fields_ = [
        ("onAttached", LISTENER_CALLBACK),
        ("onDetached", LISTENER_CALLBACK),
        ("privateData", ctypes.c_void_p),
    ]


def default_sdk_paths() -> tuple[Path, Path]:
    root = Path(__file__).resolve().parents[1]
    dll_root = root
    if not (dll_root / "Angstrong Viewer V2.1.10_240109" / "RelWithDebInfo" / "AngstrongCameraSdk.dll").exists():
        dll_root = root.parent
    dll_dir = dll_root / "Angstrong Viewer V2.1.10_240109" / "RelWithDebInfo"
    config_path = dll_dir / "configurationfiles" / "hp60c_v2_00_20230704_configEncrypt.json"
    return dll_dir, config_path


class Hp60cSdkCamera:
    def __init__(self, dll_dir: Path | None = None, config_path: Path | None = None) -> None:
        default_dll_dir, default_config_path = default_sdk_paths()
        self.dll_dir = dll_dir or default_dll_dir
        self.config_path = config_path or default_config_path
        self.dll_path = self.dll_dir / "AngstrongCameraSdk.dll"
        self._dll = None
        self._handle = ctypes.c_void_p()
        self._opened = False
        self._callbacks: dict[str, object] = {}
        self._rgb: np.ndarray | None = None
        self._depth: np.ndarray | None = None
        self._frames = 0
        self._ensure_viewer_not_running()
        self._load_sdk()

    def capture(self, timeout_s: float = 8.0, width: int = 640, height: int = 480, fps: int = 25) -> Hp60cFrameSet:
        self._start(width=width, height=height, fps=fps)
        deadline = time.time() + timeout_s
        while time.time() < deadline:
            if self._rgb is not None:
                return Hp60cFrameSet(rgb_bgr=self._rgb.copy(), depth=None if self._depth is None else self._depth.copy())
            time.sleep(0.05)
        raise Hp60cSdkError(f"Timed out waiting for HP60C RGB frame. frames={self._frames}")

    def close(self) -> None:
        if self._dll is None:
            return
        if self._opened:
            self._dll.AS_SDK_StopStream(self._handle, 0)
            self._dll.AS_SDK_CloseCamera(self._handle)
            self._opened = False
        if self._handle.value:
            self._dll.AS_SDK_DestoryCamHandle(self._handle)
            self._handle = ctypes.c_void_p()
        self._dll.AS_SDK_StopListener()
        self._dll.AS_SDK_Deinit()

    def __enter__(self) -> Hp60cSdkCamera:
        return self

    def __exit__(self, exc_type, exc, tb) -> None:
        self.close()

    def _load_sdk(self) -> None:
        if not self.dll_path.exists():
            raise Hp60cSdkError(f"AngstrongCameraSdk.dll not found: {self.dll_path}")
        if not self.config_path.exists():
            raise Hp60cSdkError(f"HP60C config file not found: {self.config_path}")

        os.add_dll_directory(str(self.dll_dir))
        dll = ctypes.CDLL(str(self.dll_path))

        self._bind(dll, "AS_SDK_Init", "?AS_SDK_Init@@YAHXZ", [], ctypes.c_int)
        self._bind(dll, "AS_SDK_Deinit", "?AS_SDK_Deinit@@YAHXZ", [], ctypes.c_int)
        self._bind(
            dll,
            "AS_SDK_StartListener",
            "?AS_SDK_StartListener@@YAHAEBUAS_LISTENER_CALLBACK@@W4AS_LISTENER_TYPE@@_N@Z",
            [ctypes.POINTER(AS_LISTENER_CALLBACK_S), ctypes.c_int, ctypes.c_bool],
            ctypes.c_int,
        )
        self._bind(dll, "AS_SDK_StopListener", "?AS_SDK_StopListener@@YAHXZ", [], ctypes.c_int)
        self._bind(
            dll,
            "AS_SDK_CreateCamHandle",
            "?AS_SDK_CreateCamHandle@@YAHAEAPEAXPEAUAS_CAM_ATTR@@@Z",
            [ctypes.POINTER(ctypes.c_void_p), ctypes.POINTER(AS_CAM_ATTR_S)],
            ctypes.c_int,
        )
        self._bind(dll, "AS_SDK_DestoryCamHandle", "?AS_SDK_DestoryCamHandle@@YAHPEAX@Z", [ctypes.c_void_p], ctypes.c_int)
        self._bind(dll, "AS_SDK_OpenCamera", "?AS_SDK_OpenCamera@@YAHPEAXPEBD@Z", [ctypes.c_void_p, ctypes.c_char_p], ctypes.c_int)
        self._bind(dll, "AS_SDK_CloseCamera", "?AS_SDK_CloseCamera@@YAHPEAX@Z", [ctypes.c_void_p], ctypes.c_int)
        self._bind(
            dll,
            "AS_SDK_RegisterStreamCallback",
            "?AS_SDK_RegisterStreamCallback@@YAHPEAXPEAUSTREAM_CALLBACK_S@@@Z",
            [ctypes.c_void_p, ctypes.POINTER(AS_CAM_Stream_Cb_s)],
            ctypes.c_int,
        )
        self._bind(dll, "AS_SDK_StartStream", "?AS_SDK_StartStream@@YAHPEAXH@Z", [ctypes.c_void_p, ctypes.c_int], ctypes.c_int)
        self._bind(dll, "AS_SDK_StopStream", "?AS_SDK_StopStream@@YAHPEAXH@Z", [ctypes.c_void_p, ctypes.c_int], ctypes.c_int)
        self._bind(
            dll,
            "AS_SDK_SetStreamParam",
            "?AS_SDK_SetStreamParam@@YAHPEAXW4MEDIA_TYPE_E@@PEBUSTREAM_PARAM_S@@@Z",
            [ctypes.c_void_p, ctypes.c_int, ctypes.POINTER(AS_STREAM_Param_s)],
            ctypes.c_int,
        )

        ret = dll.AS_SDK_Init()
        if ret != 0:
            raise Hp60cSdkError(f"AS_SDK_Init failed: {ret}")
        self._dll = dll

    @staticmethod
    def _bind(dll: ctypes.CDLL, public_name: str, export_name: str, argtypes: list, restype) -> None:
        func = getattr(dll, export_name)
        func.argtypes = argtypes
        func.restype = restype
        setattr(dll, public_name, func)

    @staticmethod
    def _ensure_viewer_not_running() -> None:
        result = subprocess.run(
            ["tasklist", "/FI", "IMAGENAME eq AngstrongViewer.exe", "/FO", "CSV", "/NH"],
            capture_output=True,
            text=True,
            encoding="mbcs",
            errors="replace",
            check=False,
        )
        if "AngstrongViewer.exe" in result.stdout:
            raise Hp60cSdkError(
                "AngstrongViewer.exe is running and may occupy the HP60C camera stream. "
                "Close Angstrong Viewer, then run this command again."
            )

    def _start(self, width: int, height: int, fps: int) -> None:
        if self._dll is None:
            raise Hp60cSdkError("HP60C SDK is not loaded")
        stream_cb = STREAM_CALLBACK(self._on_frame)
        stream_cb_s = AS_CAM_Stream_Cb_s(stream_cb, None)
        attach_cb = LISTENER_CALLBACK(lambda attr, private: self._on_attached(attr, stream_cb_s, width, height, fps))
        detach_cb = LISTENER_CALLBACK(lambda attr, private: None)
        listener = AS_LISTENER_CALLBACK_S(attach_cb, detach_cb, None)

        self._callbacks["stream_cb"] = stream_cb
        self._callbacks["stream_cb_s"] = stream_cb_s
        self._callbacks["attach_cb"] = attach_cb
        self._callbacks["detach_cb"] = detach_cb
        self._callbacks["listener"] = listener

        ret = self._dll.AS_SDK_StartListener(ctypes.byref(listener), AS_LISTENNER_TYPE_USB, True)
        if ret != 0:
            raise Hp60cSdkError(f"AS_SDK_StartListener failed: {ret}")

    def _on_attached(
        self,
        attr_p: ctypes.POINTER(AS_CAM_ATTR_S),
        stream_cb_s: AS_CAM_Stream_Cb_s,
        width: int,
        height: int,
        fps: int,
    ) -> None:
        if self._dll is None or self._opened:
            return
        attr = attr_p.contents
        if attr.type != AS_CAMERA_ATTR_WIN_USB:
            return
        win_attrs = attr.attr.winAttrs
        if win_attrs.vid != HP60C_VID or win_attrs.pid != HP60C_PID:
            return

        ret = self._dll.AS_SDK_CreateCamHandle(ctypes.byref(self._handle), attr_p)
        if ret != 0:
            raise Hp60cSdkError(f"AS_SDK_CreateCamHandle failed: {ret}")

        ret = self._dll.AS_SDK_OpenCamera(self._handle, str(self.config_path).encode("mbcs"))
        if ret != 0:
            raise Hp60cSdkError(f"AS_SDK_OpenCamera failed: {ret}")
        self._opened = True

        ret = self._dll.AS_SDK_RegisterStreamCallback(self._handle, ctypes.byref(stream_cb_s))
        if ret != 0:
            raise Hp60cSdkError(f"AS_SDK_RegisterStreamCallback failed: {ret}")

        stream_param = AS_STREAM_Param_s(width, height, fps)
        for media_type in (AS_MEDIA_TYPE_DEPTH, AS_MEDIA_TYPE_RGB):
            ret = self._dll.AS_SDK_SetStreamParam(self._handle, media_type, ctypes.byref(stream_param))
            if ret != 0:
                raise Hp60cSdkError(f"AS_SDK_SetStreamParam failed: media_type={media_type} ret={ret}")

        ret = self._dll.AS_SDK_StartStream(self._handle, DEPTH_IMG_FLG | RGB_IMG_FLG)
        if ret != 0:
            raise Hp60cSdkError(f"AS_SDK_StartStream failed: {ret}")

    def _on_frame(self, _handle: ctypes.c_void_p, data_p: ctypes.POINTER(AS_SDK_Data_s), _private: ctypes.c_void_p) -> None:
        data = data_p.contents
        self._frames += 1
        if self._rgb is None and data.rgbImg.size:
            self._rgb = self._copy_rgb(data.rgbImg)
        if self._depth is None and data.depthImg.size:
            self._depth = self._copy_depth(data.depthImg)

    @staticmethod
    def _copy_rgb(frame: AS_Frame_s) -> np.ndarray:
        expected = frame.width * frame.height * 3
        if frame.size != expected:
            raise Hp60cSdkError(f"Unexpected RGB frame size: width={frame.width} height={frame.height} size={frame.size}")
        raw = ctypes.string_at(frame.data, frame.size)
        return np.frombuffer(raw, dtype=np.uint8).reshape((frame.height, frame.width, 3)).copy()

    @staticmethod
    def _copy_depth(frame: AS_Frame_s) -> np.ndarray:
        if frame.size == frame.width * frame.height * 2:
            raw = ctypes.string_at(frame.data, frame.size)
            return np.frombuffer(raw, dtype=np.uint16).reshape((frame.height, frame.width)).copy()
        if frame.size == frame.width * frame.height * 4:
            raw = ctypes.string_at(frame.data, frame.size)
            return np.frombuffer(raw, dtype=np.float32).reshape((frame.height, frame.width)).copy()
        raise Hp60cSdkError(f"Unexpected depth frame size: width={frame.width} height={frame.height} size={frame.size}")


def capture_hp60c_frame(timeout_s: float = 8.0) -> Hp60cFrameSet:
    with Hp60cSdkCamera() as camera:
        return camera.capture(timeout_s=timeout_s)
