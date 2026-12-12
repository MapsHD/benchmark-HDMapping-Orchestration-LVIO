# Helper image lvio-raport (Step 10): converts results/RAPORT.md into the self-contained RAPORT.pdf.
#   pandoc       Markdown (GitHub flavour) -> HTML
#   WeasyPrint   HTML + pdf.css -> PDF (page layout, bookmarks, page numbers)
#   Pillow       downscales the embedded images
#   BeautifulSoup rewrites links and images in the HTML
# The scripts are mounted at run time (create_raport.sh), so editing them needs no rebuild.
FROM ubuntu:24.04

ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && \
    apt-get install -y --no-install-recommends \
        pandoc \
        weasyprint \
        python3-bs4 \
        python3-pil \
        fonts-dejavu-core \
        fontconfig && \
    rm -rf /var/lib/apt/lists/* && \
    fc-cache -f
