import json, tempfile, unittest
from pathlib import Path
from unittest.mock import patch
from PIL import Image
from agent import deepseek_vision

class FakeResponse:
    def __enter__(self): return self
    def __exit__(self, *args): pass
    def read(self):
        return json.dumps({'choices':[{'message':{'content':json.dumps({'objects':[{'label':'PCB','bbox_xyxy':[2,3,20,30]}]})}}]}).encode()

class TestDeepseek(unittest.TestCase):
    def test_detection(self):
        with tempfile.TemporaryDirectory() as name:
            folder=Path(name)
            Image.new('RGB',(100,100)).save(folder/'rgb_undistorted.png')
            key=folder/'key'
            key.write_text('test',encoding='utf8')
            with patch('agent.deepseek_vision.urllib.request.urlopen',return_value=FakeResponse()):
                result=json.loads(deepseek_vision.detect(folder,key).read_text(encoding='utf8'))
            self.assertEqual(result['objects'][0]['bbox_xyxy'],[2,3,20,30])
            self.assertEqual(result['capture_folder'],folder.name)

if __name__=='__main__': unittest.main()
