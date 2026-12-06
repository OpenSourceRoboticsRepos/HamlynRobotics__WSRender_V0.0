# WSRender (RA-L 2019) -- headless replication with GNU Octave (MATLAB is not available).
#
# Build:
#   docker build --progress=plain -t osrr/hamlynrobotics__wsrender_v0.0:demo .
# Run the demo (paper Use Case 1 = UseCases/Ex1_SingleEvaluate sections 4 and 5):
#   docker run --rm --name osrr_wsrender osrr/hamlynrobotics__wsrender_v0.0:demo
# Faster smoke run (coarser joint sampling, larger tolerance):
#   docker run --rm --name osrr_wsrender -e WSR_N_UC1=20 -e WSR_N_UC5=15 -e WSR_TOL=0.03 \
#       osrr/hamlynrobotics__wsrender_v0.0:demo
# Interactive Octave with the toolbox on the path:
#   docker run --rm -it --name osrr_wsrender osrr/hamlynrobotics__wsrender_v0.0:demo octave-cli
#
# Env: WSR_N_UC1 (joint samples per joint for dVRK/Omni, default 60 as in Ex1),
#      WSR_N_UC5 (Puma560-AKB/Stanford, default 40), WSR_TOL (max |diff| vs authors' values, 0.02),
#      WSR_CASES (default "dVRK,Omni", ~17 min; adding puma560akb,stanford runs Ex1 section 5
#      dynamic indices, >30 min each and NOT verified, see log).
#
# The toolbox needs Peter Corke's Robotics Toolbox 10 (classdef SerialLink/SE3), which does not run
# in Octave; docker/octave_shims/ contains a minimal kinematics-only port (Link/Revolute/SerialLink
# fkine+jacob0+inertia, mdl_puma560akb/mdl_stanford with their dynamic parameters) plus Octave stand-ins for MATLAB-only
# builtins (boundary, libpointer, degtorad). tb_optparse.m is taken unmodified from the
# spatial-math toolbox. Upstream files are not modified. CPU only.
FROM gnuoctave/octave:9.4.0

ARG SMTB_COMMIT=6eeff4a79f14286705560b84f1fe72e0b7e0e7f7
RUN mkdir -p /opt/smtb_min && \
    curl -fsSL -o /opt/smtb_min/tb_optparse.m \
      https://raw.githubusercontent.com/petercorke/spatialmath-matlab/${SMTB_COMMIT}/tb_optparse.m

COPY . /opt/WSRender
ENV WSRENDER_DIR=/opt/WSRender WSRENDER_WORK=/tmp/wsrender_work
WORKDIR /opt/WSRender
CMD ["octave-cli", "--no-gui", "/opt/WSRender/docker/run_demo.m"]
