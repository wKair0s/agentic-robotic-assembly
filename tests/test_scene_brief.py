import json
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch
from agent.scene_brief import build_brief
from agent.agent_planner import review, compact_brief

class Response:
    def __enter__(self): return self
    def __exit__(self, *args): pass
    def read(self):
        answer={'scene_summary':'目标在图中左侧','objects':[{'id':'1','idea':'检查边缘','uncertainties':['夹爪未知']}]}
        return json.dumps({'choices':[{'message':{'content':json.dumps(answer,ensure_ascii=False)}}]}).encode()

class Tests(unittest.TestCase):
    def test_compact_keeps_objects_and_limits_relations(self):
        objects = [{'id': str(i), 'label': 'x', 'bbox_rgb_xyxy': [i*10, 0, i*10+4, 4]} for i in range(10)]
        relations = [{'from_id': str(i), 'to_id': str(j)} for i in range(10) for j in range(i+1, 10)]
        brief = {'objects': objects, 'relations': relations, 'capture_folder': 'demo', 'meaning': 'uncertain'}
        result = compact_brief(brief)
        self.assertEqual(len(result['objects']), 10)
        self.assertLessEqual(len(result['relations']), 30)
        self.assertTrue(any('未列关系' in text for text in result['limits']))

    def test_unknown_depth_and_external_review(self):
        scene={'capture_folder':'demo','objects':[{'id':'1','label':'PCB','bbox_rgb_undistorted_xyxy':[1,2,10,11],
               'valid_depth_fraction':0.1,'region_observation':{'region_xyz_median_mm':[1,2,3]}}], 'relations':[], 'table_plane':{}}
        brief=build_brief(scene)
        self.assertIsNone(brief['objects'][0]['region_xyz_median_camera_mm'])
        self.assertTrue(any('背景' in x for x in brief['objects'][0]['uncertainties']))
        with patch.dict('os.environ', {'DEEPSEEK_API_KEY':'dummy'}), patch('agent.agent_planner.urlopen',return_value=Response()):
            with TemporaryDirectory() as tmp:
                output=review(Path(tmp),brief,Path('unused'))
                result=json.loads(output.read_text(encoding='utf-8'))
        self.assertFalse(result['execution_enabled'])
        self.assertEqual(result['review']['objects'][0]['id'],'1')

if __name__=='__main__': unittest.main()
