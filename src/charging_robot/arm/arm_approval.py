"""Operator approvals scoped to one live panel terminal. No ROS calls."""
from charging_robot.paths import PROJECT_ROOT
import json
import os
from pathlib import Path
import re
import sys
import time

from charging_robot.shared.json_file import write_json

LOGS = PROJECT_ROOT/'logs'
LOCK = Path('/tmp/charging_navigation_panel.lock')
RUNS = Path.home()/'charging_socket_vision/results/realtime_runs'


def check_session(state, action):
    record = json.loads(state.read_text())
    invocation = record['invocation']
    pid = int(LOCK.read_text().splitlines()[0])
    if (not re.fullmatch('[a-f0-9]{32}', invocation) or
            state != LOGS/state.parent.name/('arm-tool-'+invocation+'.json') or
            not state.parent.name.endswith('_'+str(pid)) or pid <= 0 or not Path('/proc',str(pid)).is_dir() or
            record['action'] != action or record['phase'] != 'running' or
            (action == 'test' and record.get('scan_test') is not True) or
            os.environ.get('ROS_DOMAIN_ID') != '67' or os.environ.get('ROS_LOCALHOST_ONLY') != '1' or
            not sys.stdin.isatty()):
        raise RuntimeError('当前面板、现场终端或隔离域不匹配')
    return invocation


def home_context():
    # A completed insertion can change the meaning of Home while its dialog is open.
    files = ('workflow_cycle.json', 'latest_insertion_execution_feedback.json',
             'last_inserted_trajectory.json')
    return {name: (RUNS/name).stat().st_mtime_ns if (RUNS/name).exists() else None for name in files}


def consume_home(state):
    token = check_session(state, 'home')
    ticket = state.with_suffix('.home-once')
    grant = json.loads(ticket.read_text())
    ticket.unlink()
    if (grant['invocation'] != token or grant['kind'] != 'home_with_retreat' or
            grant['context'] != home_context() or not 0 <= time.monotonic()-grant['approved_at'] <= 20):
        raise RuntimeError('回位确认过期或退枪记录已变化，请重新核实')


def issue_test(state, identity, approved_at):
    write_json(state.with_suffix('.test-step'), dict(kind='panel_test', stage='camera',
               identity=identity, approved_at=approved_at))


def main():
    try:
        consume_home(Path(os.environ['CHARGE_VIEW_HOME']))
    except Exception as error:
        sys.exit('[未回位] 本轮面板授权不可用，'+str(error))
