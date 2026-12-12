#!/bin/bash
# Step 10: the report of every result of Steps 3-9 (see README.md, Step 10):
#   results/RAPORT.md   for developers, with links to the results files (create_raport.py, on the host)
#   results/RAPORT.pdf  for the end user, self-contained (md_to_pdf.py in the lvio-raport image)
set -uo pipefail

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
# shellcheck source=../../algos_lib.sh
source "$SCRIPT_DIR/../../algos_lib.sh"

IMAGE_NAME="lvio-raport"   # pandoc + WeasyPrint + Pillow, built from this folder
RESULTS_DIR="$LVIO_ROOT/results"
PDF=1
JOBS="$(nproc 2>/dev/null || echo 4)"

usage() {
    cat <<EOF
Usage: $0 [--results-dir DIR] [--no-pdf] [--jobs N]

Collects what Steps 3-9 wrote into one report of every algorithm, dataset and sequence, with all
their values and images. Data only, in algorithms.conf and sequences.conf order.
  1. <results-dir>/RAPORT.md   python3 on the host (standard library): the developer's copy, with
                               links to the results files
  2. <results-dir>/RAPORT.pdf  Docker image $IMAGE_NAME (pandoc, WeasyPrint): the end user's copy,
                               self-contained (images embedded and downscaled, no links to files)

  --results-dir DIR   results of Steps 3-9                         (default: results)
  --no-pdf            write only RAPORT.md (no Docker)
  --jobs N            processes downscaling the PDF images        (default: all CPUs, $JOBS)

The first run builds the image $IMAGE_NAME (about 1 min). The report always covers every algorithm
and sequence (ONLY_ALGOS / ONLY_SEQUENCES are ignored).
EOF
}

while [[ $# -gt 0 ]]; do
    case "$1" in
        --results-dir) RESULTS_DIR="${2:?--results-dir needs a value}"; shift 2 ;;
        --no-pdf)      PDF=0; shift ;;
        --jobs)        JOBS="${2:?--jobs needs a value}"; shift 2 ;;
        -h|--help)     usage; exit 0 ;;
        *)             echo "ERROR: unknown argument: $1" >&2; usage >&2; exit 1 ;;
    esac
done

if ! [[ "$JOBS" =~ ^[1-9][0-9]*$ ]]; then
    echo "ERROR: --jobs must be a positive integer, got '$JOBS'" >&2; exit 1
fi
if ! command -v python3 >/dev/null; then
    echo "ERROR: python3 is needed on the host (standard library only)" >&2; exit 1
fi
RESULTS_DIR="$(realpath -m "$RESULTS_DIR")"
if [ ! -d "$RESULTS_DIR" ]; then
    echo "ERROR: no results directory $RESULTS_DIR (run Steps 3-9)" >&2; exit 1
fi
MD="$RESULTS_DIR/RAPORT.md"
PDF_FILE="$RESULTS_DIR/RAPORT.pdf"

# Every sequence (id=DATASET=bag) and algorithm (id=dir=distro=DATASETS), in conf order.
SEQS=()
while IFS=$'\t' read -r seq dataset bag; do SEQS+=("$seq=$dataset=$bag"); done < <(ONLY_SEQUENCES='' seq_rows)
ALGOS=()
while IFS=$'\t' read -r distro dir id _input datasets; do
    ALGOS+=("$id=$dir=$distro=$datasets")
done < <(ONLY_ALGOS='' algo_rows)

echo "=== Markdown report"
python3 "$SCRIPT_DIR/create_raport.py" \
    --results "$RESULTS_DIR" --root "$LVIO_ROOT" --output "$MD" \
    --sequences "${SEQS[@]}" --algos "${ALGOS[@]}"
status=$?

if [ "$PDF" -eq 1 ] && [ -f "$MD" ]; then
    echo "=== PDF report"
    echo "Building helper image '$IMAGE_NAME'..."
    if docker build -q -t "$IMAGE_NAME" "$SCRIPT_DIR" >/dev/null; then
        docker run --rm --init --user "$(id -u):$(id -g)" -e HOME=/tmp \
            -v "$RESULTS_DIR":/results \
            -v "$SCRIPT_DIR":/app:ro \
            "$IMAGE_NAME" python3 /app/md_to_pdf.py \
                --input /results/RAPORT.md --output /results/RAPORT.pdf --css /app/pdf.css --jobs "$JOBS"
        pdf_status=$?
    else
        echo "ERROR: could not build $IMAGE_NAME" >&2
        pdf_status=1
    fi
    [ "$pdf_status" -ne 0 ] && status=$pdf_status
fi

echo "==========================================="
echo "Report: $MD"
[ "$PDF" -eq 1 ] && echo "        $PDF_FILE"
if [ "$status" -ne 0 ]; then
    echo "FAILED: see the [raport] / [raport-pdf] lines above" >&2
    exit "$status"
fi
echo "DONE"
