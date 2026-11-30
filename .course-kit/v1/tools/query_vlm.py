#!/usr/bin/env python3
"""Inspect a vision endpoint and replay its response; never publishes ROS commands."""

import argparse
import base64
from datetime import datetime, timezone
import hashlib
import json
import mimetypes
import os
from pathlib import Path
import sys
import time
from urllib.error import HTTPError, URLError
from urllib.parse import urlparse
from urllib.request import Request, urlopen


def canonical(value):
    return json.dumps(value, ensure_ascii=False, sort_keys=True, separators=(',', ':'))


def digest(data):
    return hashlib.sha256(data).hexdigest()


def read_env(path):
    """Read simple KEY=value lines as data, without evaluating shell code."""
    values = {}
    if path:
        for line in Path(path).read_text().splitlines():
            line = line.strip()
            if not line or line.startswith('#'):
                continue
            if line.startswith('export '):
                line = line[7:]
            key, separator, value = line.partition('=')
            if not separator or not key.strip().replace('_', '').isalnum():
                raise ValueError('Файл окружения должен содержать только KEY=value')
            values[key.strip()] = value.strip().strip('\"\'')
    return values


def parse_observation(raw):
    value = json.loads(raw)
    allowed = {'traffic_light', 'direction_sign', 'lane_visible', 'confidence', 'evidence'}
    if not isinstance(value, dict) or set(value) != allowed:
        raise ValueError('Неверный набор полей диагностического наблюдения')
    if value['traffic_light'] not in ('none', 'red', 'yellow', 'green', 'unknown'):
        raise ValueError('Недопустимое значение traffic_light')
    if value['direction_sign'] not in ('none', 'left', 'right', 'straight', 'unknown'):
        raise ValueError('Недопустимое значение direction_sign')
    if type(value['lane_visible']) is not bool:
        raise ValueError('lane_visible должен быть bool')
    confidence = value['confidence']
    if type(confidence) not in (int, float) or not 0 <= confidence <= 1:
        raise ValueError('confidence должен принадлежать [0,1]')
    if not isinstance(value['evidence'], str) or not 1 <= len(value['evidence']) <= 800:
        raise ValueError('evidence должен содержать 1–800 символов')
    return value


def read_response(response):
    if not isinstance(response, dict):
        raise ValueError('Ответ endpoint должен быть объектом JSON')
    choices = response.get('choices', [])
    if not isinstance(choices, list) or not choices or not isinstance(choices[0], dict):
        raise ValueError('Endpoint не вернул choices')
    choice = choices[0]
    message = choice.get('message', {})
    if not isinstance(message, dict):
        raise ValueError('Endpoint не вернул объект message')
    raw = message.get('content')
    if not isinstance(raw, str) or not raw.strip():
        raise ValueError('Нет завершённого текстового content; проверьте thinking и лимит токенов')
    if choice.get('finish_reason') in ('length', 'content_filter'):
        raise ValueError('Ответ обрезан или отфильтрован; это не валидное наблюдение')
    return raw, parse_observation(raw)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--image', type=Path)
    parser.add_argument('--prompt', type=Path)
    parser.add_argument('--schema', type=Path)
    parser.add_argument('--env-file', type=Path)
    parser.add_argument('--base-url', help='Chat API base URL; e.g. /v1 or /api for Open WebUI')
    parser.add_argument('--model', help='Exact provider model ID; no implicit model substitution')
    parser.add_argument('--output', type=Path, help='New directory for a real request and response')
    parser.add_argument('--replay', type=Path, help='Existing run directory; performs no network call')
    parser.add_argument('--timeout', type=float, default=90)
    parser.add_argument('--max-tokens', type=int, default=512)
    parser.add_argument('--provider', choices=('compatible', 'alibaba', 'vllm'), default='compatible')
    parser.add_argument('--json-object', action='store_true', help='Use only after confirming provider support')
    parser.add_argument('--thinking', choices=('default', 'off'), default='default')
    args = parser.parse_args(argv)
    if args.replay:
        manifest = json.loads((args.replay / 'request.json').read_text())
        if manifest.get('kind') != 'live_api_run':
            raise ValueError('Запись не обозначена как настоящий API-прогон')
        raw, observation = read_response(json.loads((args.replay / 'response.json').read_text()))
        print(json.dumps({'mode': 'replay', 'recorded_model': manifest['model_id'],
                          'observation': observation}, ensure_ascii=False, indent=2))
        return 0

    env = read_env(args.env_file)
    base_url = args.base_url or env.get('VLM_API_BASE') or os.getenv('VLM_API_BASE')
    model_id = args.model or env.get('VLM_MODEL_ID') or os.getenv('VLM_MODEL_ID')
    api_key = env.get('VLM_API_KEY') or os.getenv('VLM_API_KEY')
    if not all((base_url, model_id, api_key, args.image, args.prompt, args.schema, args.output)):
        raise ValueError('Для live нужны image, prompt, schema, output, API base, exact model ID и VLM_API_KEY')
    parsed = urlparse(base_url)
    if parsed.scheme not in ('http', 'https') or not parsed.netloc or parsed.username or parsed.password or parsed.query or parsed.fragment:
        raise ValueError('API base должен быть http(s) URL без секрета, query или fragment')
    if args.max_tokens < 32 or not 0 < args.timeout <= 300:
        raise ValueError('Проверьте max-tokens и timeout')
    image = args.image.read_bytes()
    if len(image) > 10 * 1024 * 1024:
        raise ValueError('Для учебного опыта используйте изображение меньше 10 MiB')
    mime = mimetypes.guess_type(args.image.name)[0]
    if mime not in ('image/png', 'image/jpeg', 'image/webp'):
        raise ValueError('Поддерживаются PNG/JPEG/WebP')
    prompt = args.prompt.read_text()
    schema = json.loads(args.schema.read_text())
    if not isinstance(schema, dict) or schema.get('$id') != 'course-vlm-observation-v1':
        raise ValueError('Этот диагностический клиент поддерживает только course-vlm-observation-v1')
    generation = {'temperature': 0, 'max_tokens': args.max_tokens,
                  'provider': args.provider, 'thinking': args.thinking,
                  'response_format': 'json_object' if args.json_object else 'text'}
    key_payload = {'image_sha256': digest(image), 'prompt_sha256': digest(prompt.encode()),
                   'model_id': model_id, 'generation_config': generation,
                   'schema_version': schema['$id'], 'schema_sha256': digest(canonical(schema).encode()),
                   'api_base': base_url.rstrip('/')}
    data_url = 'data:' + mime + ';base64,' + base64.b64encode(image).decode()
    body = {'model': model_id, 'temperature': 0, 'max_tokens': args.max_tokens,
            'messages': [{'role': 'user', 'content': [
                {'type': 'text', 'text': prompt},
                {'type': 'image_url', 'image_url': {'url': data_url}},
            ]}]}
    if args.json_object:
        body['response_format'] = {'type': 'json_object'}
    if args.thinking == 'off':
        if args.provider == 'alibaba':
            body['enable_thinking'] = False
        elif args.provider == 'vllm':
            body['chat_template_kwargs'] = {'enable_thinking': False}
        else:
            raise ValueError('Для thinking=off выберите alibaba или vllm после проверки сервера')
    args.output.mkdir(parents=True, exist_ok=False)
    manifest = {'kind': 'live_api_run', 'created_utc': datetime.now(timezone.utc).isoformat(),
                **key_payload, 'cache_key': digest(canonical(key_payload).encode()),
                'input_name': args.image.name}
    (args.output / 'request.json').write_text(json.dumps(manifest, ensure_ascii=False, indent=2) + '\n')
    request = Request(base_url.rstrip('/') + '/chat/completions',
                      data=json.dumps(body).encode(),
                      headers={'Authorization': 'Bearer ' + api_key,
                               'Content-Type': 'application/json'})
    started = time.monotonic()
    try:
        with urlopen(request, timeout=args.timeout) as connection:
            payload = connection.read(4 * 1024 * 1024)
    except (HTTPError, URLError) as error:
        # Do not print server bodies or headers: they can echo credentials.
        code = getattr(error, 'code', 'network_error')
        (args.output / 'error.json').write_text(json.dumps({'kind': 'transport_error', 'code': code}) + '\n')
        raise ValueError(f'API-запрос не выполнен: {code}; ключ/ответ сервера не выводятся') from None
    try:
        response = json.loads(payload)
    except (json.JSONDecodeError, UnicodeDecodeError):
        text = payload.decode('utf-8', errors='replace').replace(api_key, '[REDACTED]')
        (args.output / 'response-body.txt').write_text(text)
        invalid = {'status': 'invalid', 'reason': 'HTTP body is not JSON',
                   'latency_s': round(time.monotonic() - started, 3)}
        (args.output / 'validation.json').write_text(json.dumps(invalid, indent=2) + '\n')
        print(json.dumps(invalid, indent=2))
        return 2
    (args.output / 'response.json').write_text(json.dumps(response, ensure_ascii=False, indent=2) + '\n')
    result = {'latency_s': round(time.monotonic() - started, 3),
              'usage': response.get('usage') if isinstance(response, dict) else None,
              'reported_model': response.get('model') if isinstance(response, dict) else None,
              'status': 'invalid'}
    try:
        raw, observation = read_response(response)
        result.update(status='valid', observation=observation)
    except (ValueError, KeyError, TypeError, IndexError) as error:
        result['reason'] = str(error)
    (args.output / 'validation.json').write_text(json.dumps(result, ensure_ascii=False, indent=2) + '\n')
    print(json.dumps(result, ensure_ascii=False, indent=2))
    return 0 if result['status'] == 'valid' else 2


if __name__ == '__main__':
    try:
        raise SystemExit(main())
    except (ValueError, OSError, json.JSONDecodeError) as error:
        print(str(error), file=sys.stderr)
        raise SystemExit(2)
