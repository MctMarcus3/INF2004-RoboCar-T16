"""Optional per-Windows-account password storage beside a PC connection profile.

Profiles remain shareable JSON. Password sidecars contain only Windows DPAPI
ciphertext and must not be committed/shared. No machine-wide DPAPI flag is used.
"""
import ctypes
import hashlib
import json
import os
from ctypes import wintypes
from dataclasses import asdict
from pathlib import Path


class DataBlob(ctypes.Structure):
    _fields_ = (("cbData", wintypes.DWORD), ("pbData", ctypes.POINTER(ctypes.c_ubyte)))


def profile_identity(settings):
    return hashlib.sha256(json.dumps(asdict(settings), sort_keys=True).encode("utf-8")).hexdigest()


def secret_path(profile_path):
    path = Path(profile_path)
    return path.with_name(path.name + ".secrets")


def _crypt(data, protect):
    if os.name != "nt":
        raise ValueError("Remembered passwords are supported only on this Windows account")
    if len(data) > 8192:
        raise ValueError("Invalid protected password-store size")
    crypt = ctypes.WinDLL("crypt32", use_last_error=True)
    kernel = ctypes.WinDLL("kernel32", use_last_error=True)
    kernel.LocalFree.argtypes = (ctypes.c_void_p,)
    kernel.LocalFree.restype = ctypes.c_void_p
    buffer = ctypes.create_string_buffer(data)
    source = DataBlob(len(data), ctypes.cast(buffer, ctypes.POINTER(ctypes.c_ubyte)))
    destination = DataBlob()
    if protect:
        function = crypt.CryptProtectData
        function.argtypes = (ctypes.POINTER(DataBlob), wintypes.LPCWSTR, ctypes.c_void_p,
                            ctypes.c_void_p, ctypes.c_void_p, wintypes.DWORD, ctypes.POINTER(DataBlob))
        arguments = (ctypes.byref(source), "CSC16 robot connection passwords", None, None,
                     None, 1, ctypes.byref(destination))
    else:
        function = crypt.CryptUnprotectData
        function.argtypes = (ctypes.POINTER(DataBlob), ctypes.c_void_p, ctypes.c_void_p,
                            ctypes.c_void_p, ctypes.c_void_p, wintypes.DWORD, ctypes.POINTER(DataBlob))
        arguments = (ctypes.byref(source), None, None, None, None, 1, ctypes.byref(destination))
    function.restype = wintypes.BOOL
    if not function(*arguments):
        raise ValueError("Windows could not protect/unlock passwords for the current account")
    try:
        return ctypes.string_at(destination.pbData, destination.cbData)
    finally:
        kernel.LocalFree(ctypes.cast(destination.pbData, ctypes.c_void_p))


def _validate_password(value):
    if not isinstance(value, str) or len(value) > 63 or any(ord(c) < 32 or ord(c) > 126 for c in value):
        raise ValueError("Password store contains an invalid value")
    return value


def save_passwords(profile_path, identity, mqtt_password="", wifi_password=""):
    document = dict(identity=identity, mqtt_password=_validate_password(mqtt_password),
                    wifi_password=_validate_password(wifi_password))
    encrypted = _crypt(json.dumps(document).encode("utf-8"), True)
    secret_path(profile_path).write_bytes(encrypted)


def load_passwords(profile_path, identity):
    path = secret_path(profile_path)
    if not path.exists():
        return None
    if path.stat().st_size > 8192:
        raise ValueError("Invalid protected password-store size")
    try:
        data = json.loads(_crypt(path.read_bytes(), False).decode("utf-8"))
        if not isinstance(data, dict) or set(data) != {"identity", "mqtt_password", "wifi_password"}:
            raise ValueError("Invalid protected password store; enter passwords again")
        if data.get("identity") != identity:
            raise ValueError("Saved passwords belong to a different profile; enter them again")
        return {name: _validate_password(data[name]) for name in ("mqtt_password", "wifi_password")}
    except (UnicodeError, KeyError, json.JSONDecodeError) as exc:
        raise ValueError("Invalid protected password store; enter passwords again") from exc


def forget_passwords(profile_path):
    path = secret_path(profile_path)
    if path.exists():
        path.unlink()
