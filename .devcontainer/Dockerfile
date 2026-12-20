# Pin the ESP-IDF image so Windows/Dev Containers and CI use the same toolchain.
# `latest` is a moving tag; this project is validated against the 6.0.3 line.
ARG DOCKER_TAG=v6.0.3
FROM espressif/idf:${DOCKER_TAG}

ENV LC_ALL=C.UTF-8
ENV LANG=C.UTF-8

RUN apt-get update -y \
    && apt-get install -y udev python3-pil \
    && rm -rf /var/lib/apt/lists/*

# The ESP-IDF python env is first on PATH after export.sh; make Pillow available
# there too so the documented `python3 tests/hmi_ui_preview/render_previews.py`
# flow works inside the container.
RUN /opt/esp/python_env/idf6.0_py3.12_env/bin/python -m pip install --no-cache-dir pillow==10.2.0

RUN echo "source /opt/esp/idf/export.sh > /dev/null 2>&1" >> ~/.bashrc

ENTRYPOINT [ "/opt/esp/entrypoint.sh" ]

CMD ["/bin/bash", "-c"]
