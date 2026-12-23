import json
import unittest
from pathlib import Path
from unittest.mock import patch
from scene_brief import build_brief
from agent_planner import review

class Response:
    def __enter__(self): return self
    def __exit__(self, *args): pass
    def read(self):
        answer={'scene_summary':'目标在图中左侧','objects':[{'id':'1','idea':'检查边缘','uncertainties':['夹爪未知']}]}
        return json.dumps({'choices':[{'message':{'content':json.dumps(answer,ensure_ascii=False)}}]}).encode()

class Tests(unittest.TestCase):
    def test_unknown_depth_and_external_review(self):
        scene={'capture_folder':'demo','objects':[{'id':'1','label':'PCB','bbox_rgb_undistorted_xyxy':[1,2,10,11],
               'valid_depth_fraction':0.1,'region_observation':{'region_xyz_median_mm':[1,2,3]}}], 'relations':[], 'table_plane':{}}
        brief=build_brief(scene)
        self.assertIsNone(brief['objects'][0]['region_xyz_median_camera_mm'])
        self.assertTrue(any('背景' in x for x in brief['objects'][0]['uncertainties']))
        with patch.dict('os.environ', {'DEEPSEEK_API_KEY':'dummy'}), patch('agent_planner.urlopen',return_value=Response()):
            output=review(Path('build'),brief,Path('unused'))
        result=json.loads(output.read_text(encoding='utf-8'))
        self.assertFalse(result['execution_enabled'])
        self.assertEqual(result['review']['objects'][0]['id'],'1')

if __name__=='__main__': unittest.main()
