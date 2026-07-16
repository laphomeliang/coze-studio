"""
_utils.py

Created on: 2026-4-16
Author: 0590

通用辅助函数，供其他模块使用。
"""

import ctypes

# ---------------------------------------------------------------------------
# 默认参数
# ---------------------------------------------------------------------------
MACRO_CMD_TIMEOUT = 5000
MACRO_MOVE_CMD_TIMEOUT = 60000
MACRO_CMD_HANDLE = 0

# ---------------------------------------------------------------------------
# 错误码定义
# ---------------------------------------------------------------------------
ERROR_COMMAND_PARAMETER_INVALID = -20305,
ERROR_COMMAND_VALUE_INVALID = -20306,

# ---------------------------------------------------------------------------
# 内部异常类
# ---------------------------------------------------------------------------

class PallasException(Exception):
    """RobotSDK 异常，对应 C++ PallasException"""
    def __init__(self, code: int, message: str = ""):
        self.code = code
        self.message = message or f"PallasException(code={code})"
        super().__init__(self.message)

    def __repr__(self):
        return f"PallasException(code={self.code}, message='{self.message}')"


# ---------------------------------------------------------------------------
# 辅助函数
# ---------------------------------------------------------------------------

def _call_int(lib_func, *args) -> int:
    """调用返回 int 的 C 函数，检查错误码。"""
    result = lib_func(*args)
    if result < 0:
        import inspect
        # 获取调用者函数名
        caller_frame = inspect.currentframe().f_back
        caller_name = caller_frame.f_code.co_name if caller_frame else "unknown"
        raise PallasException(result, f"{caller_name}: 调用 {lib_func.__name__} 失败 (code={result})")
    return result

def _check_parameter(message):
    """统一错误检查参数是否有效。"""
    raise PallasException(ERROR_COMMAND_PARAMETER_INVALID, f"{message}")

def _ensure_bytes(s) -> bytes:
    """确保返回 bytes 类型。"""
    if isinstance(s, bytes):
        return s
    if isinstance(s, str):
        return s.encode("utf-8")
    return s

def _ensure_str(b) -> str:
    """确保返回 str 类型。"""
    if isinstance(b, str):
        return b
    if isinstance(b, bytes):
        return b.decode("utf-8", errors="ignore")
    return str(b)

def _free_double_array(ptr):
    """释放 double 数组内存。"""
    from ._lib import _lib  # lazy import，避免循环
    if hasattr(_lib, 'free_double_array') and ptr:
        _lib.free_double_array(ptr)

def _free_int_array(ptr):
    """释放 int 数组内存。"""
    from ._lib import _lib  # lazy import，避免循环
    if hasattr(_lib, 'free_int_array') and ptr:
        _lib.free_int_array(ptr)

def _free_bool_array(ptr):
    """释放 bool 数组内存。"""
    from ._lib import _lib  # lazy import，避免循环
    if hasattr(_lib, 'free_bool_array') and ptr:
        _lib.free_bool_array(ptr)

def _free_string(ptr):
    """释放字符串内存。"""
    from ._lib import _lib  # lazy import，避免循环
    if hasattr(_lib, 'free_string') and ptr:
        _lib.free_string(ptr)

def _free_string_array(ptr, count):
    """释放字符串数组内存。"""
    from ._lib import _lib  # lazy import，避免循环
    if hasattr(_lib, 'free_string_array') and ptr:
        _lib.free_string_array(ptr, count)

def _copy_list_to_ctypes_array(ctypes_array, source_list):
    """
    将 source_list 中的元素复制到 ctypes 数组 ctypes_array 中，
    只复制 min(len(source_list), 数组长度) 个元素，不修改数组剩余元素。
    
    :param ctypes_array: ctypes 数组对象（如 ctypes.c_double * 6）
    :param source_list: 可迭代对象，元素类型需与数组兼容
    """
    n = min(len(source_list), ctypes_array._length_)
    for i in range(n):
        ctypes_array[i] = source_list[i]