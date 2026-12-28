"""按会话编号管理采集数据，HTTP 层只负责请求、响应和下载生命周期。"""

from contextlib import ExitStack, contextmanager

from fastapi import APIRouter, Depends, HTTPException, Request, Response
from fastapi.responses import StreamingResponse
from pydantic import BaseModel, ConfigDict, Field

from vla_datacenter.api.dependencies import DataDep
from vla_datacenter.api.validation import NO_STORE, validate, validate_post
from vla_datacenter.runtime.data import DataManager
from vla_datacenter.runtime.resources import Conflict
from vla_datacenter.types.data import RecordingInfo, RecordingList

router = APIRouter(prefix="/api/recordings", tags=["数据管理"])


class Selection(BaseModel):
    model_config = ConfigDict(extra="forbid", strict=True)
    session_ids: list[str] = Field(min_length=1)


class Confirmation(BaseModel):
    model_config = ConfigDict(extra="forbid", strict=True)
    confirmed: bool


class DeleteSelection(Selection, Confirmation):
    pass


@contextmanager
def _handle_errors():
    try:
        yield
    except FileNotFoundError as exc:
        raise HTTPException(404, "采集记录不存在，请刷新", headers=NO_STORE) from exc
    except Conflict as exc:
        raise HTTPException(409, str(exc), headers=NO_STORE) from exc
    except ValueError as exc:
        raise HTTPException(422, str(exc), headers=NO_STORE) from exc
    except OSError as exc:
        raise HTTPException(
            503, "操作未完成，请刷新列表并检查采集磁盘和权限", headers=NO_STORE
        ) from exc


class _DownloadResponse(StreamingResponse):
    """先完成预检再发送响应头，直到传输结束或客户端断开才释放占用。"""

    def __init__(self, data: DataManager, ids: list[str]):
        name = ids[0] if len(ids) == 1 else f"recordings-{len(ids)}"
        with ExitStack() as stack:
            stream = stack.enter_context(data.download(ids))
            super().__init__(
                stream,
                media_type="application/zip",
                headers={
                    **NO_STORE,
                    "Content-Disposition": f'attachment; filename="{name}.zip"',
                },
            )
            self._cleanup = stack.pop_all()

    async def __call__(self, scope, receive, send):
        with self._cleanup:
            await super().__call__(scope, receive, send)


@router.get("", summary="按采集时间倒序列出记录及磁盘用量")
def recordings(request: Request, response: Response, data: DataDep) -> RecordingList:
    validate(request)
    response.headers.update(NO_STORE)
    with _handle_errors():
        return data.list_recordings()


@router.get("/{session_id}", summary="查询一条采集记录")
def get_recording(
    session_id: str, request: Request, response: Response, data: DataDep
) -> RecordingInfo:
    validate(request)
    response.headers.update(NO_STORE)
    with _handle_errors():
        return data.get_recording(session_id)


@router.get(
    "/{session_id}/download",
    response_class=StreamingResponse,
    responses={200: {"content": {"application/zip": {}}}},
    summary="下载单条原始采集数据",
)
def download(session_id: str, request: Request, data: DataDep):
    validate(request)
    with _handle_errors():
        return _DownloadResponse(data, [session_id])


@router.post(
    "/download",
    dependencies=[Depends(validate_post)],
    response_class=StreamingResponse,
    responses={200: {"content": {"application/zip": {}}}},
    summary="打包下载多条采集数据",
)
def download_many(body: Selection, data: DataDep):
    with _handle_errors():
        return _DownloadResponse(data, body.session_ids)


@router.delete(
    "/{session_id}", dependencies=[Depends(validate_post)], summary="永久删除一条记录"
)
def delete(session_id: str, body: Confirmation, response: Response, data: DataDep):
    response.headers.update(NO_STORE)
    with _handle_errors():
        return {"deleted": data.delete([session_id], confirmed=body.confirmed)}


@router.post(
    "/delete", dependencies=[Depends(validate_post)], summary="永久删除多条记录"
)
def delete_many(body: DeleteSelection, response: Response, data: DataDep):
    response.headers.update(NO_STORE)
    with _handle_errors():
        return {"deleted": data.delete(body.session_ids, confirmed=body.confirmed)}
