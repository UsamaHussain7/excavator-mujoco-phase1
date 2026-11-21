# Distributed under the OSI-approved BSD 3-Clause License.  See accompanying
# file Copyright.txt or https://cmake.org/licensing for details.

cmake_minimum_required(VERSION 3.5)

file(MAKE_DIRECTORY
  "/home/hussain/excavator_simulator_mujoco/build/_deps/ccd-src"
  "/home/hussain/excavator_simulator_mujoco/build/_deps/ccd-build"
  "/home/hussain/excavator_simulator_mujoco/build/_deps/ccd-subbuild/ccd-populate-prefix"
  "/home/hussain/excavator_simulator_mujoco/build/_deps/ccd-subbuild/ccd-populate-prefix/tmp"
  "/home/hussain/excavator_simulator_mujoco/build/_deps/ccd-subbuild/ccd-populate-prefix/src/ccd-populate-stamp"
  "/home/hussain/excavator_simulator_mujoco/build/_deps/ccd-subbuild/ccd-populate-prefix/src"
  "/home/hussain/excavator_simulator_mujoco/build/_deps/ccd-subbuild/ccd-populate-prefix/src/ccd-populate-stamp"
)

set(configSubDirs )
foreach(subDir IN LISTS configSubDirs)
    file(MAKE_DIRECTORY "/home/hussain/excavator_simulator_mujoco/build/_deps/ccd-subbuild/ccd-populate-prefix/src/ccd-populate-stamp/${subDir}")
endforeach()
if(cfgdir)
  file(MAKE_DIRECTORY "/home/hussain/excavator_simulator_mujoco/build/_deps/ccd-subbuild/ccd-populate-prefix/src/ccd-populate-stamp${cfgdir}") # cfgdir has leading slash
endif()
