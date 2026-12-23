"""Build an observation-only brief for an agent from a saved workspace scene."""
import json
from pathlib import Path


def build_brief(scene):
    objects = []
    memory = scene.get('scene_memory', {})
    tracks = {item['detection_id']: item for item in memory.get('observed', [])}
    for obj in scene.get('objects', []):
        observation = obj.get('region_observation') or {}
        mask = obj.get('mask_file') is not None
        fraction = obj.get('valid_depth_fraction', 0)
        uncertainties = ['类别和检测框需要核验', '夹爪参数与可抓取面未知', '遮挡和碰撞尚未检查', '机器人坐标和可达性未验证']
        if not mask:
            uncertainties.append('深度来自检测框，可能混入背景或其他物体')
        if fraction < 0.5 or not observation:
            uncertainties.append('有效深度不足，无法判断区域三维位置')
        if (scene.get('table_plane') or {}).get('status') != 'estimated':
            uncertainties.append('桌面平面未知，不能判断相对桌面高度')
        objects.append({
            'id': obj['id'], 'label': obj['label'],
            'track_id': tracks.get(obj['id'], {}).get('track_id'),
            'association': tracks.get(obj['id'], {}).get('association'),
            'bbox_rgb_xyxy': obj['bbox_rgb_undistorted_xyxy'],
            'region_xyz_median_camera_mm': observation.get('region_xyz_median_mm') if fraction >= 0.5 else None,
            'region_depth_p10_p50_p90_mm': observation.get('depth_p10_p50_p90_mm') if fraction >= 0.5 else None,
            'valid_depth_fraction': fraction,
            'observation_type': 'mask_region' if mask else 'bounding_box_region',
            'grasp_idea': '先确认目标边界、可夹持部位及附近空间，再选择夹持方式；当前没有可执行抓取位姿。',
            'uncertainties': uncertainties,
        })
    labels = {str(o['id']): o['label'] for o in objects}
    relations = []
    for item in scene.get('relations', []):
        relations.append({'from_id': item['from'], 'from_label': labels.get(str(item['from'])),
                          'to_id': item['to'], 'to_label': labels.get(str(item['to'])),
                          'image_box_center_direction': item['image_box_center_direction'],
                          'basis': '图像中检测框中心的相对方位，不代表三维相邻或支撑关系'})
    return {'capture_folder': scene['capture_folder'], 'timestamp_us': scene.get('timestamp_us'),
            'coordinate_frame': scene.get('coordinate_frame'), 'execution_enabled': False,
            'source': '本地规则生成的 Agent 输入摘要',
            'meaning': '区域统计可能包含背景，不能作为目标位姿或抓取点。',
            'scene_memory': {field: memory[field] for field in ('status', 'unobserved_ids', 'expired_ids') if field in memory},
            'objects': objects, 'relations': relations}


def save_brief(folder, scene):
    path = Path(folder) / 'agent_brief.json'
    path.write_text(json.dumps(build_brief(scene), ensure_ascii=False, indent=2), encoding='utf-8')
    return path
