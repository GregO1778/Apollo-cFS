"""Repeated worker PIDs must never overwrite retained diagnostic evidence."""
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock, patch
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import original_runtime

class WorkerLogPreservationTests(unittest.TestCase):
    def test_reused_pid_preserves_history_and_creates_distinct_logs(self):
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory);logs=root/'logs';logs.mkdir()
            historical=logs/'AS512-12345.log';historical.write_bytes(b'historical flight evidence')
            connection=Mock();connection.recv.return_value={'command':'close'}
            computer=Mock();computer.status.return_value={'cycles':0}
            with patch.object(original_runtime,'ROOT',root), patch.object(original_runtime.os,'getpid',return_value=12345), patch.object(original_runtime.os,'dup2'), patch.object(original_runtime,'Computer',return_value=computer):
                original_runtime.worker(connection,'AS512')
                original_runtime.worker(connection,'AS512')
            self.assertEqual(historical.read_bytes(),b'historical flight evidence')
            self.assertEqual(len(list(logs.glob('AS512-12345-*.log'))),2)
            self.assertEqual(connection.close.call_count,2)
