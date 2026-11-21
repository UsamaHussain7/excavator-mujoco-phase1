# Distributed under the OSI-approved BSD 3-Clause License.  See accompanying
# file Copyright.txt or https://cmake.org/licensing for details.

cmake_minimum_required(VERSION 3.5)

file(MAKE_DIRECTORY
  "/home/hussain/excavator_simulator_mujoco/build/_deps/marchingcubecpp-src"
  "/home/hussain/excavator_simulator_mujoco/build/_deps/marchingcubecpp-build"
  "/home/hussain/excavator_simulator_mujoco/build/_deps/marchingcubecpp-subbuild/marchingcubecpp-populate-prefix"
  "/home/hussain/excavator_simulator_mujoco/build/_deps/marchingcubecpp-subbuild/marchingcubecpp-populate-prefix/tmp"
  "/home/hussain/excavator_simulator_mujoco/build/_deps/marchingcubecpp-subbuild/marchingcubecpp-populate-prefix/src/marchingcubecpp-populate-stamp"
  "/home/hussain/excavator_simulator_mujoco/build/_deps/marchingcubecpp-subbuild/marchingcubecpp-populate-prefix/src"
  "/home/hussain/excavator_simulator_mujoco/build/_deps/marchingcubecpp-subbuild/marchingcubecpp-populate-prefix/src/marchingcubecpp-populate-stamp"
)

set(configSubDirs )
foreach(subDir IN LISTS configSubDirs)
    file(MAKE_DIRECTORY "/home/hussain/excavator_simulator_mujoco/build/_deps/marchingcubecpp-subbuild/marchingcubecpp-populate-prefix/src/marchingcubecpp-populate-stamp/${subDir}")
endforeach()
if(cfgdir)
  file(MAKE_DIRECTORY "/home/hussain/excavator_simulator_mujoco/build/_deps/marchingcubecpp-subbuild/marchingcubecpp-populate-prefix/src/marchingcubecpp-populate-stamp${cfgdir}") # cfgdir has leading slash
endif()
