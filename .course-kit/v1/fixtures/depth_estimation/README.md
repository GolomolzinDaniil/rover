# Depth Estimation: настоящая модель и RGB Gazebo

Дополнительный опыт лекции 10, без новых критериев ПР. Модель
`depth-anything/Depth-Anything-V2-Small-hf`, revision
`5426e4f0f36572d16453bbda7a8389317b1bef99`, Apache-2.0.
Веса скачиваются отдельно и в kit не включаются.

`recorded/gazebo-start`, `gazebo-turn`, `gazebo-stop` содержат настоящие
результаты CPU inference от 9 ноября 2026. Исходные RGB получены камерой
симулятора: первые два — на трассе2025, третий — на сцене `perception_lab`.
Это предсказание обученной модели по RGB, не depth-сенсор Gazebo и не
независимый эталон расстояний. Тексты и изображения курса — CC BY 4.0;
скрипт/конфигурация — Apache-2.0.

## Посмотреть сохранённый результат без установки ML

Из корня своего репозитория с распакованным kit:

```bash
python3 .course-kit/v1/tools/run_depth.py \
  --replay .course-kit/v1/fixtures/depth_estimation/recorded/gazebo-start
```

Replay проверяет SHA файлов и выводит сохранённые сведения. Он не загружает
веса, не вызывает модель и не подтверждает точность карты. Откройте
`input.png` и `relative-inverse-depth.png` рядом и сравните с видимой сценой.

## Запустить модель самостоятельно

Подготовка на Linux CPU, отдельно от ROS/Python окружения:

```bash
uv venv --python 3.12.16 /tmp/lecture10-depth-env
uv pip install --python /tmp/lecture10-depth-env/bin/python \
  --index-url https://download.pytorch.org/whl/cpu \
  torch==2.15.0+cpu torchvision==0.29.2+cpu
uv pip install --python /tmp/lecture10-depth-env/bin/python \
  -r .course-kit/v1/fixtures/depth_estimation/requirements.txt
```

Подготовка требует сети. Следующий первый запуск скачает официальный
checkpoint фиксированной ревизии. Каталог output должен быть новым:

```bash
/tmp/lecture10-depth-env/bin/python .course-kit/v1/tools/run_depth.py \
  --image .course-kit/v1/fixtures/depth_estimation/recorded/gazebo-start/input.png \
  --cache-dir /tmp/lecture10-depth-cache --output /tmp/depth-live-01
```

Для повторного запуска без сети добавить `--offline` и выбрать другой output.
Потом повторить на `gazebo-turn` и своём сохранённом RGB. Скрипт использует
CPU, четыре потока; параметры среды записываются в `report.json`.

## Что сохраняется и что означает число

- `relative-inverse-depth.npy` — float32-предсказание, интерполированное
  в исходный размер RGB, без min–max нормировки. Больший q соответствует
  предсказанию «ближе». Единиц измерения нет.
- `relative-inverse-depth.png` — только визуализация: min–max отдельно для
  данного кадра, тёмное дальше, светлое ближе. Шкала PNG не является метрами.
- `samples.json` — 40×30 выборок для интерактива; полная карта сохранена отдельно.
- `report.json` — ID/revision модели, SHA входа и файлов, размер тензора,
  версии библиотек и время forward+resize без загрузки весов.

Одинаковая яркость на разных PNG не означает одинаковую дальность.
Интерполяция может дать небольшое отрицательное q рядом с границей:
это не физическая отрицательная дистанция. Относительный q нельзя записывать
в метрические поля `SceneDescription` или использовать как готовую Z для
построения метрического облака. В этом опыте метрическая калибровка не выполнялась.

Источники: [модель](https://huggingface.co/depth-anything/Depth-Anything-V2-Small-hf),
[статья V2](https://arxiv.org/abs/2406.09414),
[DPT](https://arxiv.org/abs/2103.13413).
