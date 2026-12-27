FROM gitlab.laas.fr:4567/agimus-project/agimus_dev_container@sha256:e9ce5b4bd3ae6287dba50c009d049ab06424d7893a4a4a6d6743f093d8656a0d

USER root
COPY dependencies/install-runtime /usr/local/bin/agimus-lite-install-runtime
RUN /usr/local/bin/agimus-lite-install-runtime apt
COPY .cache/wheels/*.whl .cache/runtime-sources/*.tar /tmp/agimus-lite-build/
RUN source /opt/ros/humble/setup.bash && /usr/local/bin/agimus-lite-install-runtime
COPY dependencies/container-env /usr/local/bin/agimus-lite-env

USER gepetto
WORKDIR /work/agimus_lite
ENTRYPOINT ["/usr/local/bin/agimus-lite-env"]
CMD ["bash"]
