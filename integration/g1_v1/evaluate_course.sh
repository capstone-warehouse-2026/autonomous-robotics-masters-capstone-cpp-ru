#!/usr/bin/env bash
# Сборка, вывод модели и оценка получают отдельные минимальные наборы подключённых файлов.
set -euo pipefail
root="$(cd "$(dirname "$0")/../.." && pwd)"
if (( $# < 2 )); then
  echo "Usage: $0 DATASET WORK_DIR [--scenario NAME | --case ID] [--jobs N]" >&2
  exit 2
fi
dataset="$(realpath -e "$1")"
mkdir -p "$2"
work="$(realpath -e "$2")"
shift 2
mode="${G1_EVALUATION_MODE:-replay}"
if [[ "$mode" != replay && "$mode" != archived ]]; then
  echo "G1_EVALUATION_MODE must be replay or archived" >&2
  exit 2
fi
# Git Bash сохраняет пути контейнера; в пути Windows преобразуются только источники подключений.
windows_host=no
case "$(uname -s)" in
  MINGW*|MSYS*|CYGWIN*)
    windows_host=yes
    export MSYS_NO_PATHCONV=1 MSYS2_ARG_CONV_EXCL='*'
    ;;
esac
mount_arg() {
  local source="$1" target="$2" access="${3-readonly}"
  if [[ "$windows_host" == yes ]]; then source="$(cygpath -am "$source")"; fi
  if [[ "$source" == *','* ]]; then
    echo "Docker bind paths containing commas are unsupported: $source" >&2
    return 2
  fi
  printf 'type=bind,src=%s,dst=%s%s' "$source" "$target" "${access:+,$access}"
}

image="${G1_COURSE_IMAGE:-capstone-dev:local}"
# Разрешаем изменяемый тег один раз: все три этапа используют один и тот же локальный образ.
image_id="$(docker image inspect --format '{{.Id}}' "$image")"
for directory in inputs truth; do test -d "$dataset/$directory"; done
# Docker разрешает символьную ссылку в корне подключаемого каталога. Дерево общих входов
# должно быть отдельным и не содержать ссылок, даже если сам DATASET указан через ссылку.
public_trees=(inputs)
if [[ "$mode" == replay ]]; then public_trees+=(models); fi
for directory in "${public_trees[@]}"; do
  public="$dataset/$directory"
  if [[ ! -d "$public" || -L "$public" ]] ||
      [[ -n "$(find "$public" -type l -print -quit)" ]]; then
    echo "Public $directory must be a directory without symbolic links" >&2
    exit 2
  fi
  public="$(realpath -e "$public")"
  for private_name in truth raw source-series waves training-data archived-estimates; do
    private="$dataset/$private_name"
    [[ -e "$private" ]] || continue
    private="$(realpath -e "$private")"
    if [[ "$public" == "$private" || "$public" == "$private/"* || "$private" == "$public/"* ]]; then
      echo "Public $directory overlaps evaluator/private data: $private_name" >&2
      exit 2
    fi
  done
done
if [[ "$mode" == replay ]]; then
  test -d "$dataset/models"
  if [[ -e "$work/predictions" ]]; then
    echo "Use a fresh WORK_DIR: predictions already exist" >&2
    exit 2
  fi
else
  test -d "$dataset/archived-estimates"
fi
if [[ -e "$work/results" ]]; then
  echo "Use a fresh WORK_DIR: results already exist" >&2
  exit 2
fi

mkdir -p "$work/builds"
build="$(mktemp -d "$work/builds/current.XXXXXXXX")"
mkdir -p "$build/source/capstone_localization" "$build/driver"
package="$root/ros2_ws/src/capstone_localization"
paths=(CMakeLists.txt package.xml src include launch maps models)
# До экспорта отвергаем ссылки: они могут вывести за пределы пакета к локальным данным.
if [[ -n "$(find "${paths[@]/#/$package/}" -type l -print -quit)" ]]; then
  echo "Source export must not contain symlinks" >&2
  exit 2
fi
tar -C "$package" --exclude=.cache --exclude=.git --exclude=truth --exclude=raw \
  --exclude=build --exclude=install --exclude=log -cf - "${paths[@]}" |
  tar -C "$build/source/capstone_localization" -xf -
cp "$root/ml/localization/course_evaluate.py" "$build/driver/course_evaluate.py"
printf '%s\n' "$image_id" > "$build/image-id.txt"
(cd "$build/source" && find . -type f -print0 | LC_ALL=C sort -z | xargs -0 sha256sum) > "$build/source.sha256"
sha256sum "$build/driver/course_evaluate.py" > "$build/driver.sha256"

base=(docker run --rm --network none --cap-drop ALL
      --security-opt no-new-privileges --entrypoint /bin/bash
      -e PYTHONDONTWRITEBYTECODE=1 -e PYTHONNOUSERSITE=1 -e HOME=/tmp)
# В Linux каталоги mktemp принадлежат вызвавшему пользователю и имеют права 0700.
# После сброса прав DAC сохраняем этого пользователя, чтобы результаты не принадлежали root.
if [[ "$windows_host" == no ]]; then base+=(--user "$(id -u):$(id -g)"); fi
# Всегда собираем текущий код в новом каталоге; готовый install из кэша не используем.
"${base[@]}" --mount "$(mount_arg "$build/source" /source)" \
  --mount "$(mount_arg "$build" /build '')" "$image_id" -ec '
    source /opt/ros/jazzy/setup.bash
    cd /build
    MAKEFLAGS=-j2 colcon --log-base /build/log build \
      --base-paths /source/capstone_localization --build-base /build/build \
      --install-base /build/install --packages-select capstone_localization \
      --executor sequential --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
    for binary in localization_replay localization_metrics; do
      test -x "/build/install/capstone_localization/lib/capstone_localization/$binary"
    done
  '
runtime="$build/install"
driver="$build/driver/course_evaluate.py"
common=(--mount "$(mount_arg "$driver" /driver/course_evaluate.py)"
        --mount "$(mount_arg "$runtime" /runtime)"
        --mount "$(mount_arg "$dataset/inputs" /inputs)")
if [[ "$mode" == replay ]]; then
  mkdir "$work/predictions"
  "${base[@]}" "${common[@]}" --mount "$(mount_arg "$dataset/models" /models)" \
    --mount "$(mount_arg "$work/predictions" /predictions '')" "$image_id" -ec '
      source /opt/ros/jazzy/setup.bash
      test -x /runtime/capstone_localization/lib/capstone_localization/localization_replay
      python3 /driver/course_evaluate.py infer --inputs /inputs --model /models \
        --predictions /predictions \
        --executable /runtime/capstone_localization/lib/capstone_localization/localization_replay "$@"
    ' g1 "$@"
  predictions="$work/predictions"
else
  predictions="$dataset/archived-estimates"
fi
mkdir "$work/results"
# Только этот процесс получает каталог truth вместе с оценками, доступными лишь для чтения.
"${base[@]}" "${common[@]}" --mount "$(mount_arg "$predictions" /predictions)" \
  --mount "$(mount_arg "$dataset/truth" /truth)" \
  --mount "$(mount_arg "$work/results" /results '')" "$image_id" -ec '
    source /opt/ros/jazzy/setup.bash
    test -x /runtime/capstone_localization/lib/capstone_localization/localization_metrics
    python3 /driver/course_evaluate.py score --inputs /inputs --truth /truth \
      --predictions /predictions --results /results \
      --executable /runtime/capstone_localization/lib/capstone_localization/localization_metrics "$@"
  ' g1 "$@"
echo "G1 evaluation: image=$image_id build=$build mode=$mode"
