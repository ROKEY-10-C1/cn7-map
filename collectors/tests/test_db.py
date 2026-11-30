"""db: 실제 PostgreSQL의 시험용 스키마(cell_test_<임의>)에 쓰고 끝에 지운다. CELL_DB_URL이 없으면 건너뜀."""
import os
import uuid

import pytest

psycopg = pytest.importorskip("psycopg")
URL = os.environ.get("CELL_DB_URL")
pytestmark = pytest.mark.skipif(not URL, reason="CELL_DB_URL 없음")

from collectors import db  # noqa: E402
from collectors.derive import Deriver  # noqa: E402

RUN = "11111111-1111-4111-8111-111111111111"


@pytest.fixture
def conn():
    name = "cell_test_" + uuid.uuid4().hex[:8]
    c = db.connect(URL, name)
    yield c
    c.rollback()
    c.execute(f"DROP SCHEMA {name} CASCADE")
    c.commit()
    c.close()


def one_run():
    d = Deriver(new_id=lambda: RUN)
    rows = d.on_clock(.1, .1)
    for t, topic, text in ((1, "/mount_robot/left/cmd", "FL:judge"), (2, "/mount_robot/left/state", "FL:judge:done"),
                           (3, "/amr/state", "charging")):
        rows += d.on_message(topic, text, float(t))
    return rows


def fetch(c, sql):
    rows = c.execute(sql).fetchall()
    c.commit()
    return rows


def test_one_run_lands(conn):
    db.insert(conn, one_run())
    assert fetch(conn, "SELECT host, result, complete FROM runs") == [("10.10.0.2", "ok", True)]
    assert fetch(conn, "SELECT actor, wheel, step, result FROM step_results") == [("mount_left", "FL", "judge", "done")]
    assert fetch(conn, "SELECT wheel, mounted, fastened FROM wheel_results") == [("FL", True, False)]


def test_same_rows_twice_no_duplicate(conn):
    rows = one_run()
    db.insert(conn, rows)
    db.insert(conn, rows)
    assert fetch(conn, "SELECT count(*) FROM step_results") == [(1,)]
    assert fetch(conn, "SELECT count(*) FROM runs") == [(1,)]


def test_start_then_end_merge(conn):
    rows = one_run()
    start, rest = rows[0], rows[1:]
    db.insert(conn, [start])
    db.insert(conn, rest)
    assert fetch(conn, "SELECT host, result FROM runs") == [("10.10.0.2", "ok")]


def test_connect_twice_keeps_tables(conn):
    db.insert(conn, one_run())
    schema = fetch(conn, "SELECT current_schema()")[0][0]
    db.connect(URL, schema).close()                      # 다시 연결해도 표·자료 그대로
    assert fetch(conn, "SELECT count(*) FROM runs") == [(1,)]


def test_recording_metadata_inserted(conn):
    db.insert(conn, one_run())
    rec = dict(recording_id="22222222-2222-4222-8222-222222222222", run_id=RUN, vehicle=1, actor="mount_left",
               wheel="FL", step="judge", attempt=1, reason="fail", bucket="cn7-cell-bags",
               object_key="fail/%s/FL/judge/1.mcap" % RUN, format="mcap", size_bytes=1234,
               sha256="deadbeef", sim_start_s=1.0, sim_end_s=2.0, topics=["/clock", "/mount_robot/left/state"])
    db.insert_recording(conn, rec)
    db.insert_recording(conn, rec)                       # 같은 recording_id는 한 번만
    assert fetch(conn, "SELECT bucket, object_key, reason, format FROM recordings") == [
        ("cn7-cell-bags", "fail/%s/FL/judge/1.mcap" % RUN, "fail", "mcap")]
    assert fetch(conn, "SELECT count(*) FROM recordings") == [(1,)]
