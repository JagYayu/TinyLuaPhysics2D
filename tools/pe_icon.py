"""Embed a multi-size application icon into the LOVE executable.

Windows only. Uses Win32 resource update APIs (via ctypes) on a copy of
love.exe before the .love archive is appended for fused releases.
"""
import ctypes
import ctypes.wintypes as wt
import os
import struct

from PIL import Image
import pefile

RT_ICON = 3
RT_GROUP_ICON = 14
LANG_EN_US = 1033
LOAD_LIBRARY_AS_DATAFILE = 0x00000002

kernel32 = ctypes.WinDLL("kernel32", use_last_error=True)
kernel32.BeginUpdateResourceW.argtypes = [wt.LPCWSTR, wt.BOOL]
kernel32.BeginUpdateResourceW.restype = wt.HANDLE
kernel32.UpdateResourceW.argtypes = [wt.HANDLE, ctypes.c_void_p, ctypes.c_void_p, wt.WORD, ctypes.c_void_p, wt.DWORD]
kernel32.UpdateResourceW.restype = wt.BOOL
kernel32.EndUpdateResourceW.argtypes = [wt.HANDLE, wt.BOOL]
kernel32.EndUpdateResourceW.restype = wt.BOOL
kernel32.FreeLibrary.argtypes = [wt.HMODULE]
kernel32.FreeLibrary.restype = wt.BOOL


def _enum_pe_resources(exe_path):
    """Return [(type_id, name_id, lang_id)] for RT_ICON/RT_GROUP_ICON."""
    pe = pefile.PE(exe_path, fast_load=False)
    found = []
    if not hasattr(pe, "DIRECTORY_ENTRY_RESOURCE"):
        return found
    for type_entry in pe.DIRECTORY_ENTRY_RESOURCE.entries:
        if type_entry.id not in (RT_ICON, RT_GROUP_ICON):
            continue
        if not hasattr(type_entry, "directory"):
            continue
        for name_entry in type_entry.directory.entries:
            if not hasattr(name_entry, "directory"):
                continue
            name_id = name_entry.id if name_entry.name is None else None
            if name_id is None:
                continue
            for lang_entry in name_entry.directory.entries:
                found.append((int(type_entry.id), int(name_id), int(lang_entry.id)))
    pe.close()
    return found


def _parse_ico(path):
    data = open(path, "rb").read()
    reserved, kind, count = struct.unpack_from("<HHH", data, 0)
    if reserved != 0 or kind != 1 or count <= 0:
        raise ValueError("invalid ICO header")
    entries = []
    for i in range(count):
        width, height, colors, res, planes, bits, size, offset = struct.unpack_from("<BBBBHHII", data, 6 + i * 16)
        entries.append((width, height, colors, res, planes, bits, data[offset:offset + size]))
    return entries


def make_ico(png_path, ico_path):
    os.makedirs(os.path.dirname(ico_path), exist_ok=True)
    image = Image.open(png_path).convert("RGBA")
    sizes = [(16, 16), (24, 24), (32, 32), (48, 48), (64, 64), (128, 128), (256, 256)]
    image.save(ico_path, format="ICO", sizes=sizes)
    return ico_path


def embed_icon(exe_path, png_path, ico_path=None):
    if os.name != "nt":
        raise RuntimeError("embed_icon is only supported on Windows")
    if ico_path is None:
        ico_path = os.path.join(os.path.dirname(exe_path), "TinyLuaPhysics2D-Playground.ico")
    make_ico(png_path, ico_path)
    entries = _parse_ico(ico_path)
    old_resources = _enum_pe_resources(exe_path)
    handle = kernel32.BeginUpdateResourceW(os.path.abspath(exe_path), False)
    if not handle:
        raise ctypes.WinError(ctypes.get_last_error())
    failed = False
    try:
        for rtype, name_id, lang_id in old_resources:
            if not kernel32.UpdateResourceW(handle, ctypes.c_void_p(rtype), ctypes.c_void_p(name_id), lang_id, None, 0):
                raise ctypes.WinError(ctypes.get_last_error())
        group_entries = []
        for index, (width, height, colors, res, planes, bits, blob) in enumerate(entries, start=1):
            buffer = ctypes.create_string_buffer(blob, len(blob))
            if not kernel32.UpdateResourceW(handle, ctypes.c_void_p(RT_ICON), ctypes.c_void_p(index), LANG_EN_US, ctypes.cast(buffer, ctypes.c_void_p), len(blob)):
                raise ctypes.WinError(ctypes.get_last_error())
            w = 0 if width >= 256 else width
            h = 0 if height >= 256 else height
            group_entries.append(struct.pack("<BBBBHHIH", w, h, colors, res, planes, bits, len(blob), index))
        group = struct.pack("<HHH", 0, 1, len(group_entries)) + b"".join(group_entries)
        group_buffer = ctypes.create_string_buffer(group, len(group))
        if not kernel32.UpdateResourceW(handle, ctypes.c_void_p(RT_GROUP_ICON), ctypes.c_void_p(1), LANG_EN_US, ctypes.cast(group_buffer, ctypes.c_void_p), len(group)):
            raise ctypes.WinError(ctypes.get_last_error())
        if not kernel32.EndUpdateResourceW(handle, False):
            raise ctypes.WinError(ctypes.get_last_error())
        handle = None
    finally:
        if handle and not failed:
            try:
                kernel32.EndUpdateResourceW(handle, True)
            except Exception:
                pass
    return len(entries)


def verify_icon(exe_path):
    """Return the installed icon group dimensions if the executable has one."""
    pe = pefile.PE(exe_path, fast_load=False)
    try:
        groups = []
        sizes = []
        icons = {}
        for type_entry in pe.DIRECTORY_ENTRY_RESOURCE.entries:
            if type_entry.id == RT_ICON:
                for name_entry in type_entry.directory.entries:
                    if not hasattr(name_entry, "directory"):
                        continue
                    for lang_entry in name_entry.directory.entries:
                        data_entry = lang_entry.data.struct
                        icons[int(name_entry.id)] = pe.get_data(data_entry.OffsetToData, data_entry.Size)
            elif type_entry.id == RT_GROUP_ICON:
                for name_entry in type_entry.directory.entries:
                    if not hasattr(name_entry, "directory"):
                        continue
                    for lang_entry in name_entry.directory.entries:
                        data_entry = lang_entry.data.struct
                        blob = pe.get_data(data_entry.OffsetToData, data_entry.Size)
                        if len(blob) < 6:
                            continue
                        reserved, kind, count = struct.unpack_from("<HHH", blob, 0)
                        dims = []
                        for i in range(count):
                            w, h, colors, res, planes, bits, size, icon_id = struct.unpack_from("<BBBBHHIH", blob, 6 + i * 14)
                            dims.append((256 if w == 0 else w, 256 if h == 0 else h, icon_id, size))
                        groups.append(dims)
        return groups, icons
    finally:
        pe.close()


if __name__ == "__main__":
    import sys
    exe, png = sys.argv[1], sys.argv[2]
    print("embedded", embed_icon(exe, png), "icon sizes")
