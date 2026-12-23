"""Request a non-executable scene review from DeepSeek using local scene statistics."""
import json
import os
from pathlib import Path
from urllib.error import HTTPError
from urllib.request import Request, urlopen


def compact_brief(brief, neighbors=3):
    """Keep all objects and local image relations; preserve full data on disk."""
    objs = brief['objects']
    def center(obj):
        x0, y0, x1, y1 = obj['bbox_rgb_xyxy']
        return ((x0+x1)/2, (y0+y1)/2)
    centers = {str(obj['id']): center(obj) for obj in objs}
    selected = set()
    for obj in objs:
        oid = str(obj['id'])
        x, y = centers[oid]
        nearest = sorted((other for other in objs if str(other['id']) != oid),
                         key=lambda other: ((centers[str(other['id'])][0]-x)**2 +
                                            (centers[str(other['id'])][1]-y)**2, str(other['id'])))
        for other in nearest[:neighbors]:
            selected.add(frozenset((oid, str(other['id']))))
    relations = [r for r in brief.get('relations', [])
                 if frozenset((str(r['from_id']), str(r['to_id']))) in selected]
    keys = ('id', 'label', 'track_id', 'association', 'bbox_rgb_xyxy', 'region_xyz_median_camera_mm',
            'region_depth_p10_p50_p90_mm', 'valid_depth_fraction', 'observation_type')
    return {'capture_folder': brief['capture_folder'], 'timestamp_us': brief.get('timestamp_us'),
            'coordinate_frame': brief.get('coordinate_frame'),
            'meaning': brief['meaning'], 'scene_memory': brief.get('scene_memory', {}),
            'limits': ['候选框与类别未经验证', '夹爪、遮挡、碰撞和机器人可达性未知',
                       '只列出每个对象图像中心最近的三个邻居，未列关系不代表无关系'],
            'objects': [{key: obj.get(key) for key in keys} for obj in objs], 'relations': relations}


def review(folder, brief, key_file, model='deepseek-flash', *, output_name='agent_review.json'):
    key = os.environ.get('DEEPSEEK_API_KEY') or Path(key_file).read_text(encoding='utf-8-sig').strip()
    if not key or '\n' in key:
        raise ValueError('API key must be a single line')
    prompt = ('你是工作台场景分析助手。依据输入的检测结果和区域统计，用中文简要描述目标相对方位、'
              '每个候选目标的初步抓取思路和数据缺失项。区分图像方位与三维位置。'
              '检测框可能偏移、深度混入背景，不能断言支撑关系、抓取点、位姿或可达性。'
              '不要输出机器人指令或可执行坐标。只返回 JSON，格式为 '
              '{"scene_summary":"...","objects":[{"id":"...","idea":"...","uncertainties":["..."]}]}。'
              '只使用当前帧 objects 中的 id。unobserved_ids 和 expired_ids 是历史跟踪 ID，当前帧没有对应观测。')
    payload = {'model': model, 'messages': [{'role': 'system', 'content': prompt},
        {'role': 'user', 'content': json.dumps(compact_brief(brief), ensure_ascii=False)}],
        'response_format': {'type': 'json_object'}, 'temperature': 0, 'max_tokens': 2048,
        'thinking': {'type': 'disabled'}}
    request = Request('https://api.deepseek.com/chat/completions', data=json.dumps(payload).encode(),
                      headers={'Authorization': 'Bearer '+key, 'Content-Type': 'application/json'}, method='POST')
    try:
        with urlopen(request, timeout=90) as response:
            result = json.load(response)
    except HTTPError as exc:
        raise RuntimeError(f'DeepSeek HTTP {exc.code}; check key, balance and model access') from None
    answer = json.loads(result['choices'][0]['message']['content'])
    ids = {str(obj['id']) for obj in brief['objects']}
    if not isinstance(answer.get('scene_summary'), str) or not isinstance(answer.get('objects'), list):
        raise ValueError('Invalid agent response')
    seen = set()
    for item in answer['objects']:
        if (not isinstance(item, dict) or str(item.get('id')) not in ids or str(item['id']) in seen
                or not isinstance(item.get('idea'), str) or not isinstance(item.get('uncertainties'), list)
                or not all(isinstance(value, str) for value in item['uncertainties'])):
            raise ValueError('Invalid agent object response')
        seen.add(str(item['id']))
    output = {'capture_folder': brief['capture_folder'], 'execution_enabled': False,
              'model': model, 'warning': '模型意见未经验证，不可作为执行指令。',
              'review': answer, 'usage': result.get('usage')}
    path = Path(folder) / output_name
    path.write_text(json.dumps(output, ensure_ascii=False, indent=2), encoding='utf-8')
    return path
