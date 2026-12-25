"""Ask DeepSeek for image-space candidates and validate the response locally."""
import base64
import json
import os
from pathlib import Path
import urllib.error
import urllib.request
from PIL import Image


def detect(folder, key_file, model='deepseek-flash'):
    image_path = folder / 'rgb_undistorted.png'
    with Image.open(image_path) as image:
        width, height = image.size
    key = os.environ.get('DEEPSEEK_API_KEY') or key_file.read_text(encoding='utf-8-sig').strip()
    if not key or '\n' in key:
        raise ValueError('API key file must contain only the key on one line')
    encoded = base64.b64encode(image_path.read_bytes()).decode('ascii')
    prompt = (f'Identify distinct visible objects on the work table, including each PCB separately. '
              f'Image is {width} pixels wide and {height} pixels high. '
              'Return JSON only as {"objects":[{"label":"Chinese name","bbox_xyxy":[x0,y0,x1,y1]}]}. '
              'Coordinates must be integer pixel coordinates in this image, origin top left, tight boxes. '
              'Use uncertainty in label if unsure. Do not invent hidden objects.')
    payload = {'model': model, 'messages': [{'role': 'user', 'content': [
        {'type': 'text', 'text': prompt},
        {'type': 'image_url', 'image_url': {'url': 'data:image/png;base64,' + encoded}},
    ]}], 'response_format': {'type': 'json_object'}, 'temperature': 0, 'max_tokens': 2048,
               'thinking': {'type': 'disabled'}}
    request = urllib.request.Request('https://api.deepseek.com/chat/completions',
        data=json.dumps(payload).encode(), headers={'Authorization': 'Bearer ' + key,
        'Content-Type': 'application/json'}, method='POST')
    try:
        with urllib.request.urlopen(request, timeout=90) as response:
            result = json.load(response)
    except urllib.error.HTTPError as exc:
        raise RuntimeError(f'DeepSeek HTTP {exc.code}; check key, balance and model access') from None
    content = result['choices'][0]['message'].get('content')
    if not content:
        raise ValueError('DeepSeek returned no JSON content')
    answer = json.loads(content)
    objects = answer.get('objects')
    if not isinstance(objects, list) or len(objects) > 100:
        raise ValueError('Invalid object list')
    clean = []
    for obj in objects:
        label, box = obj.get('label'), obj.get('bbox_xyxy')
        if not isinstance(label, str) or not label.strip() or len(label) > 100:
            raise ValueError('Invalid label')
        if (not isinstance(box, list) or len(box) != 4 or
            any(type(v) is not int for v in box) or
            not (0 <= box[0] < box[2] <= width and 0 <= box[1] < box[3] <= height)):
            raise ValueError('Invalid pixel bounding box from model')
        clean.append({'id': str(len(clean)+1), 'label': label, 'bbox_xyxy': box, 'source': model})
    output = {'image': image_path.name, 'image_size': [width, height], 'capture_folder': folder.name,
              'objects': clean, 'model': model, 'usage': result.get('usage')}
    path = folder / 'deepseek_detections.json'
    path.write_text(json.dumps(output, ensure_ascii=False, indent=2), encoding='utf-8')
    return path
