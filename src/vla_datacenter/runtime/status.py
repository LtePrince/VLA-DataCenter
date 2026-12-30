"""汇总采集台各模块的只读状态，保持一次查询中任务和会话的一致性。"""

from vla_datacenter.runtime.camera import CameraManager
from vla_datacenter.runtime.collection import CollectionManager
from vla_datacenter.runtime.motion import MotionManager
from vla_datacenter.runtime.resources import ResourceManager


def collection_status(
    collection: CollectionManager,
    motion: MotionManager,
    cameras: CameraManager,
    resources: ResourceManager,
) -> dict:
    with resources.lock:
        recording = collection.status()
        closing = recording.pop("closing")
        error = motion.error or collection.error
        if resources.motion_task:
            state, text = "idle", "左臂标定任务进行中"
        elif recording["session"]:
            state, text = (
                ("stopping", "正在保存") if closing else ("recording", "采集中")
            )
        elif motion.homing:
            state, text = "homing", "正在回 HOME"
        elif motion.replaying:
            state, text = "replaying", "左臂回放中"
            error = None
        elif error:
            state, text = "error", "任务中断"
        else:
            state, text = "idle", "待采集"
        return {
            **({"motion_task": resources.motion_task} if resources.motion_task else {}),
            "state": state,
            "text": text,
            "error": error,
            **recording,
            **motion.status(),
            "control": resources.controls(),
            "preview": cameras.status(),
        }
