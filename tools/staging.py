"""Create disposable build directories with the output folder's inherited ACL."""
from contextlib import contextmanager
import shutil
import uuid


@contextmanager
def staging_directory(parent, prefix):
    # Windows preserves a moved file's ACL. Python 3.13+ creates TemporaryDirectory
    # with a private ACL, which can make a published file unreadable to the user
    # when a separate build account stages it. Inherit the output ACL on creation.
    stage = parent / (prefix + uuid.uuid4().hex)
    stage.mkdir(mode=0o755)
    try:
        yield stage
    finally:
        if stage.is_symlink() or stage.resolve().parent != parent.resolve():
            raise RuntimeError('Staging directory was redirected')
        shutil.rmtree(stage)
