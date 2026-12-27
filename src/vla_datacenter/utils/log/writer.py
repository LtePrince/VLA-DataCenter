"""向标准错误异步输出，由 systemd 服务收集到 journal。"""

import logging
from queue import Full, Queue
from threading import Thread

from .formatter import StateFormatter


class LogWriter(logging.Handler):
    """首次输出时启动写线程。调用方只入队，队列满时统计丢失条数。"""

    def __init__(self, queue_size: int):
        super().__init__()
        self._queue: Queue[logging.LogRecord | None] = Queue(queue_size)
        self._thread: Thread | None = None
        self.dropped = 0

    def emit(self, record: logging.LogRecord) -> None:
        # logging.Handler.handle 已持有当前处理器的锁。
        if self._thread is None:
            output = logging.StreamHandler()
            output.setFormatter(StateFormatter())
            self._thread = Thread(
                target=self._run, args=(output,), name="vla-log-writer", daemon=True
            )
            self._thread.start()
        # 给异常消息留一个位置，避免连续状态输出占满队列。
        if record.levelno < logging.WARNING and self._queue.qsize() >= max(
            1, self._queue.maxsize - 1
        ):
            self.dropped += 1
            return
        try:
            self._queue.put_nowait(record)
        except Full:
            self.dropped += 1

    def _run(self, output: logging.StreamHandler) -> None:
        reported = 0
        while True:
            record = self._queue.get()
            try:
                if record is None:
                    return
                output.handle(record)
                if self.dropped > reported:
                    reported = self.dropped
                    output.handle(
                        logging.LogRecord(
                            __name__,
                            logging.WARNING,
                            __file__,
                            0,
                            "日志队列已满，累计丢弃 %d 条",
                            (reported,),
                            None,
                        )
                    )
            finally:
                self._queue.task_done()
                # 等待下一条消息时释放异常堆栈和设备快照。
                del record

    def flush(self) -> None:
        """等待已接收的消息输出完毕，仅在需要同步确认时调用。"""
        self._queue.join()

    def stop(self) -> None:
        with self.lock:
            if self._thread is not None:
                self._queue.put(None)
                self._thread.join()
                self._thread = None

    def reset(self, queue_size: int) -> None:
        with self.lock:
            self.stop()
            self._queue = Queue(queue_size)
            self.dropped = 0

    def close(self) -> None:
        self.stop()
        super().close()
