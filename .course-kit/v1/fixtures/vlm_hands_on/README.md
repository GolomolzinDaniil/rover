# VLM: посмотреть на кадр и проверить ответ

Входы для лекции/ПР10. Контрольные PNG созданы кодом курса и имеют известную
разметку в `inputs.json`. Это синтетические изображения, не фотографии и не
результат работы модели. Тексты/изображения — CC BY 4.0; конфигурация — Apache-2.0.

Отдельный `gazebo-start.png` — настоящий RGB-кадр камеры robocar из проверенного
симуляционного прогона 8 ноября; его источник указан в `inputs.json`.
`recorded/` содержит ответы Qwen3.8-27B на эти пять входов через Open WebUI
кафедры. Содержание ответа сохранено; служебные metadata, ID ответа и
`reasoning_content` удалены из публичной копии, что отмечено в `request.json`.
`recorded-results.json` сводит измеренные задержки и наблюдения; это маленький
учебный опыт, не benchmark качества модели.

До запроса самостоятельно запишите цвет светофора, направление знака и видимость
дороги. Затем сравните с ответом. `none` означает отсутствие объекта,
`unknown` — недостаточную информацию о присутствующем объекте. В `occluded.png`
лицевые поверхности закрыты. Четырёх картинок недостаточно для оценки качества
модели в реальном мире или калибровки confidence.

`prompt.txt` и `observation.schema.json` задают **диагностический** протокол
из пяти полей. Он не является `SceneDescription v1` и не публикуется в ROS.
Метрические расстояния и команды движения в этом опыте не запрашиваются.
Существующие `fixtures/vlm/*.json` отдельно проверяют полный ROS-контракт.

## Живой запрос, если настроен API

Обязательные тесты ПР работают без ключа. Для отдельного live-опыта настройте
свой сервис и сохраните ключ вне репозитория, например в
`/tmp/course-vlm-api.env`. Пример имён переменных, без настоящего секрета:

```text
VLM_API_KEY=your-private-key
VLM_API_BASE=https://deepcode.ci.nsu.ru/api
VLM_MODEL_ID=Qwen3.8-27B
```

Для демонстрации курса проверяется Open WebUI кафедры, ID `Qwen3.8-27B`.
`Qwen/Qwen3.8-27B` — репозиторий весов; `qwen3.8-27b` — имя другого сервиса,
Alibaba. Не переносите его в запрос кафедры. Поддержка изображений, JSON Object,
thinking и дополнительные параметры проверяются для него отдельно.

Из корня студенческого репозитория, после распаковки kit:

```bash
python3 .course-kit/v1/tools/query_vlm.py \
  --env-file /tmp/course-vlm-api.env \
  --base-url https://deepcode.ci.nsu.ru/api --model Qwen3.8-27B \
  --image .course-kit/v1/fixtures/vlm_hands_on/red-left.png \
  --prompt .course-kit/v1/fixtures/vlm_hands_on/prompt.txt \
  --schema .course-kit/v1/fixtures/vlm_hands_on/observation.schema.json \
  --max-tokens 1024 \
  --output /tmp/vlm-red-left
```

Каталог результата должен быть новым. Клиент сохраняет `request.json` с хэшами
и конфигурацией, исходный `response.json`, затем `validation.json` с задержкой,
usage (если сервис сообщает) и результатом проверки. При не-JSON HTTP body
сохраняется `response-body.txt` и причина ошибки. Неверный ответ не исправляется
вручную и не превращается в правдоподобную готовую сцену.

При подтверждённой поддержке сервиса можно добавить `--json-object`.
Для Alibaba отключение thinking: `--provider alibaba --thinking off`;
для собственного vLLM: `--provider vllm --thinking off`. Это разные API-поля.
Не добавляйте их вслепую другому совместимому endpoint. Клиент специально
проверяет протокол `course-vlm-observation-v1`, а не произвольную JSON Schema.

Повторите опыт на `green-right.png`, `occluded.png`, `no-signals.png` и своём
сохранённом кадре симулятора; для каждого выберите новый каталог. Сохраните
все результаты, включая ошибочные. `temperature=0` не является гарантией
побитовой детерминированности сервиса.

## Повтор обработки без сети

```bash
python3 .course-kit/v1/tools/query_vlm.py --replay /tmp/vlm-red-left
```

Без собственного доступа к API можно сразу проверить настоящую запись из kit:

```bash
python3 .course-kit/v1/tools/query_vlm.py \
  --replay .course-kit/v1/fixtures/vlm_hands_on/recorded/red-left
```

Replay не читает ключ и не вызывает API. Он заново проверяет
сохранённый ответ. Fixtures полного контракта `fixtures/vlm` проверяются
своим адаптером отдельно и называются mock-тестами. Ключ, полный env и
Authorization не включаются в evidence или CI.
