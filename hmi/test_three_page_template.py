"""Do not emit an HMI by modifying an unsupported project-header checksum."""
import struct
import tempfile
import unittest
from pathlib import Path
from hmi.build_three_page_panel import build, declared_project_pages

class TemplateTests(unittest.TestCase):
    def test_missing_official_template_does_not_create_output(self):
        with tempfile.TemporaryDirectory(dir='tmp') as directory:
            folder=Path(directory)
            output=folder/'output.HMI'
            with self.assertRaisesRegex(ValueError,'official-editor-saved'):
                build(folder/'missing.HMI',output)
            self.assertFalse(output.exists())

    def test_manifest_reader_preserves_header_bytes(self):
        header=bytearray(96)
        struct.pack_into('<II',header,0x18,96,3)
        references=b''.join(b'pa'.ljust(8,b'\0')+name.ljust(8,b'\0')
                            for name in (b'0.pa',b'1.pa',b'2.pa'))
        manifest=bytes(header)+references
        self.assertEqual(declared_project_pages(manifest),['0.pa','1.pa','2.pa'])
        self.assertEqual(manifest,bytes(header)+references)

    def test_inconsistent_resource_count_is_rejected(self):
        header=bytearray(96)
        struct.pack_into('<II',header,0x18,96,3)
        with self.assertRaisesRegex(ValueError,'Unsupported'):
            declared_project_pages(header)

if __name__=='__main__':unittest.main()
