"""限定在一个根目录内的本地文件操作。"""

from .storage import Storage
from .writer import StorageWriter

__all__ = ["Storage", "StorageWriter"]
