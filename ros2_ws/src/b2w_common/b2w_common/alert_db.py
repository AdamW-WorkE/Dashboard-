"""
alert_db.py
===========
Lightweight SQLite logger for alert events and clip metadata.

Belongs to b2w_common — imported by both b2w_inference and b2w_web_server.
No ROS2 dependencies; plain Python only.

DB location: ~/b2w_patrol/clips/alerts.db
Table: alerts

Schema:
    id          INTEGER PRIMARY KEY AUTOINCREMENT
    timestamp   TEXT     — ISO 8601 alert trigger time
    camera_name TEXT     — which camera triggered the alert
    class_name  TEXT     — detected class that triggered the alert
    confidence  REAL     — detection confidence [0.0, 1.0]
    clip_path   TEXT     — absolute path to .avi clip file
    mp4_path    TEXT     — absolute path to converted .mp4, NULL until converted

Public API:
    insert_alert(timestamp, camera_name, class_name, confidence, clip_path) -> int
    update_mp4_path(alert_id, mp4_path) -> None
    get_alerts(limit=50) -> list[dict]
    get_alert_by_clip(clip_path) -> dict | None

Thread safety:
    Each call opens and closes its own connection with timeout=5 and
    check_same_thread=False. SQLite's internal locking serialises concurrent
    writes. No connection pooling needed at this scale.
"""

import os
import sqlite3


_DB_PATH = os.path.join(
    os.path.expanduser('~'), 'b2w_patrol', 'clips', 'alerts.db'
)

_CREATE_TABLE = """
CREATE TABLE IF NOT EXISTS alerts (
    id          INTEGER PRIMARY KEY AUTOINCREMENT,
    timestamp   TEXT    NOT NULL,
    camera_name TEXT    NOT NULL DEFAULT '',
    class_name  TEXT    NOT NULL,
    confidence  REAL    NOT NULL,
    clip_path   TEXT    NOT NULL,
    mp4_path    TEXT
);
"""


def _connect() -> sqlite3.Connection:
    """
    Open a SQLite connection with consistent settings.

    timeout=5           — wait up to 5s if another connection holds a write
                          lock before raising OperationalError.
    check_same_thread=False — safe because we open/close per call; no pooling.
                          Required when FastAPI's thread pool calls DB helpers
                          from a different thread than the one that opened the
                          connection.
    """
    os.makedirs(os.path.dirname(_DB_PATH), exist_ok=True)
    conn = sqlite3.connect(
        _DB_PATH,
        timeout=5,
        check_same_thread=False,
    )
    conn.row_factory = sqlite3.Row
    conn.execute(_CREATE_TABLE)
    conn.commit()

    # Migrate existing DBs that predate the camera_name column.
    # ALTER TABLE ADD COLUMN is idempotent-ish — we catch the error if it
    # already exists rather than querying sqlite_master first.
    try:
        conn.execute("ALTER TABLE alerts ADD COLUMN camera_name TEXT NOT NULL DEFAULT ''")
        conn.commit()
    except sqlite3.OperationalError:
        pass  # column already exists

    return conn


def insert_alert(
    timestamp:   str,
    camera_name: str,
    class_name:  str,
    confidence:  float,
    clip_path:   str,
) -> int:
    """
    Insert a new alert record.

    Returns the auto-assigned row id (used later to update mp4_path).
    """
    with _connect() as conn:
        cursor = conn.execute(
            """
            INSERT INTO alerts (timestamp, camera_name, class_name, confidence, clip_path)
            VALUES (?, ?, ?, ?, ?)
            """,
            (timestamp, camera_name, class_name, round(confidence, 3), clip_path),
        )
        return cursor.lastrowid


def update_mp4_path(alert_id: int, mp4_path: str) -> None:
    """Set mp4_path for an existing alert record once conversion completes."""
    with _connect() as conn:
        conn.execute(
            "UPDATE alerts SET mp4_path = ? WHERE id = ?",
            (mp4_path, alert_id),
        )


def get_alerts(limit: int = 50) -> list[dict]:
    """
    Return the most recent alerts, newest first.

    Returns list of dicts with keys:
        id, timestamp, camera_name, class_name, confidence, clip_path, mp4_path
    mp4_path is None if the clip has not been converted yet.
    """
    with _connect() as conn:
        rows = conn.execute(
            """
            SELECT id, timestamp, camera_name, class_name, confidence, clip_path, mp4_path
            FROM alerts
            ORDER BY id DESC
            LIMIT ?
            """,
            (limit,),
        ).fetchall()
        return [dict(row) for row in rows]


def get_alert_by_clip(clip_path: str) -> dict | None:
    """
    Look up an alert record by its AVI clip path.

    Returns dict with keys id, mp4_path, or None if not found.
    Used by web_server_node to update mp4_path after conversion.
    """
    with _connect() as conn:
        row = conn.execute(
            "SELECT id, mp4_path FROM alerts WHERE clip_path = ?",
            (clip_path,),
        ).fetchone()
        return dict(row) if row else None
