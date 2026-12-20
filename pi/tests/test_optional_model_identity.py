"""An optional model must be frozen before its first import."""
import hashlib
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
import saturn_navigation_acceptance as acceptance

class OptionalModelIdentityTests(unittest.TestCase):
 def test_unimported_model_is_frozen_and_changes_are_visible(self):
  with tempfile.TemporaryDirectory() as directory:
   root=Path(directory); (root/'saturn_navigation_acceptance.py').write_text('# identity fixture'); module=root/'optional_vehicle.py'
   module.write_text('coefficient = 1\n')
   with patch.object(acceptance,'__file__',str(root/'saturn_navigation_acceptance.py')):
    before=acceptance.model_source_identity()
    self.assertEqual(before['optional_vehicle.py'],hashlib.sha256(module.read_bytes()).hexdigest())
    module.write_text('coefficient = 2\n')
    self.assertNotEqual(before,acceptance.model_source_identity())
    module.unlink()
    self.assertNotEqual(before,acceptance.model_source_identity())
 def test_added_optional_model_changes_identity(self):
  with tempfile.TemporaryDirectory() as directory:
   root=Path(directory); (root/'saturn_navigation_acceptance.py').write_text('# identity fixture')
   with patch.object(acceptance,'__file__',str(root/'saturn_navigation_acceptance.py')):
    before=acceptance.model_source_identity()
    (root/'optional_vehicle.py').write_text('enabled = True\n')
    self.assertNotEqual(before,acceptance.model_source_identity())
