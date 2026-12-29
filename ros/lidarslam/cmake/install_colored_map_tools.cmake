# Copyright 2026 Sasaki
# All rights reserved.
#
# Software License Agreement (BSD 2-Clause Simplified License)
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions
# are met:
#
#  * Redistributions of source code must retain the above copyright
#    notice, this list of conditions and the following disclaimer.
#  * Redistributions in binary form must reproduce the above copyright
#    notice, this list of conditions and the following disclaimer in the
#    documentation and/or other materials provided with the distribution.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
# "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
# LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR
# A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT
# HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
# SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT
# LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE,
# DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY
# THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
# (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
# OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

# Install the Python helpers of tools/colored_map and tools/gaussian_splatting
# into one directory.
#
# tools/gaussian_splatting also holds deprecation shims for modules that moved
# to tools/colored_map.  They load ../colored_map/<name>, which does not exist
# in the install prefix, so a name present in both is installed from
# colored_map only.  Installing both let the file times decide: CMake keeps the
# first file when the two have the same time and overwrites it otherwise.
function(lidarslam_install_colored_map_tools tools_dir destination)
  file(
    GLOB _moved
    RELATIVE ${tools_dir}/colored_map
    CONFIGURE_DEPENDS
    ${tools_dir}/colored_map/*.py
  )
  set(_exclude_shims)
  foreach(_name IN LISTS _moved)
    list(APPEND _exclude_shims PATTERN "${_name}" EXCLUDE)
  endforeach()
  install(
    DIRECTORY ${tools_dir}/colored_map/
    DESTINATION ${destination}
    FILES_MATCHING
    PATTERN "*.py"
  )
  install(
    DIRECTORY ${tools_dir}/gaussian_splatting/
    DESTINATION ${destination}
    FILES_MATCHING
    PATTERN "*.py"
    ${_exclude_shims}
  )
endfunction()
