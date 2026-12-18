# The quick aero bake's solvers (docs/08-aerodynamics-and-mass.md, #14): Mark Drela's XFOIL (airfoil
# polars) and AVL (vortex lattice), compiled from pinned source releases, on top of the same pinned
# Node image as scripts/node.sh, so the bake (packages/bake) runs them as local processes. Built and
# used by scripts/aero-bake.sh. Both programs are GPL; their source is fetched here, not vendored.
#
# To move to a newer release, change the URL and its SHA256 together; the build fails if they do not
# match.

ARG NODE=node:22-slim@sha256:be979e5523c76fa4d5ca4ebd3099078f220aa47ec39c48ad5b5df9314debd6eb

FROM ${NODE} AS build

ARG XFOIL_URL=https://web.mit.edu/drela/Public/web/xfoil/xfoil6.99.tgz
ARG XFOIL_SHA256=5c0250643f52ce0e75d7338ae2504ce7907f2d49a30f921826717b8ac12ebe40
ARG AVL_URL=https://web.mit.edu/drela/Public/web/avl/avl3.52.tgz
ARG AVL_SHA256=0b588ecea9222f5b625d0af0c87ae31daf3cdba1532cf0bbb36f93d6e854849b
ARG JOBS=2

ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update \
 && apt-get install -y --no-install-recommends ca-certificates curl gfortran make libx11-dev \
 && rm -rf /var/lib/apt/lists/*

WORKDIR /src
RUN curl -fsSL -o xfoil.tgz "${XFOIL_URL}" \
 && echo "${XFOIL_SHA256}  xfoil.tgz" | sha256sum -c - \
 && curl -fsSL -o avl.tgz "${AVL_URL}" \
 && echo "${AVL_SHA256}  avl.tgz" | sha256sum -c - \
 && tar xzf xfoil.tgz 2>/dev/null \
 && mkdir avl && tar xzf avl.tgz -C avl --strip-components 1 2>/dev/null

# XFOIL in double precision. Its plot library is linked in (XFOIL cannot be built without it) but the
# bake switches graphics off. -fallow-argument-mismatch: XFOIL's Fortran 77 passes scalars where
# arrays are declared, which gfortran >= 10 rejects by default.
RUN cd Xfoil/plotlib \
 && cp config.make.gfortranDP config.make \
 && make -j "${JOBS}" \
 && cd ../bin \
 && make -f Makefile_gfortran xfoil \
      FFLAGS="-O -fdefault-real-8 -fallow-argument-mismatch" \
      FFLOPT="-O -fdefault-real-8 -fallow-argument-mismatch" \
      BINDIR=/usr/local/bin

# AVL in double precision, with its own plot library and EISPACK, as its README describes.
# The release ships precompiled .mod/.o files from another gfortran version: delete them, and build
# the bin directory with one job (its Fortran modules depend on each other's build order).
RUN find avl -name '*.mod' -delete \
 && find avl -name '*.o' -delete \
 && cd avl/plotlib \
 && make gfortranDP \
 && cd ../eispack \
 && make -f Makefile.gfortran \
 && cd ../bin \
 && make -j 1 -f Makefile.gfortranDP avl PLTLIB="-lX11" \
 && install -s avl /usr/local/bin/avl

FROM ${NODE}

RUN apt-get update \
 && apt-get install -y --no-install-recommends libgfortran5 libx11-6 \
 && rm -rf /var/lib/apt/lists/*

COPY --from=build /usr/local/bin/xfoil /usr/local/bin/avl /usr/local/bin/
