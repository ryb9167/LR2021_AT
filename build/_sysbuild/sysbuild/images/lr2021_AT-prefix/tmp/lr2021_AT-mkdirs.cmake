# Distributed under the OSI-approved BSD 3-Clause License.  See accompanying
# file LICENSE.rst or https://cmake.org/licensing for details.

cmake_minimum_required(VERSION ${CMAKE_VERSION}) # this file comes with cmake

# If CMAKE_DISABLE_SOURCE_CHANGES is set to true and the source directory is an
# existing directory in our source tree, calling file(MAKE_DIRECTORY) on it
# would cause a fatal error, even though it would be a no-op.
if(NOT EXISTS "C:/Users/27201/Desktop/LR1121_AT/lr2021_AT")
  file(MAKE_DIRECTORY "C:/Users/27201/Desktop/LR1121_AT/lr2021_AT")
endif()
file(MAKE_DIRECTORY
  "C:/Users/27201/Desktop/LR1121_AT/lr2021_AT/build/lr2021_AT"
  "C:/Users/27201/Desktop/LR1121_AT/lr2021_AT/build/_sysbuild/sysbuild/images/lr2021_AT-prefix"
  "C:/Users/27201/Desktop/LR1121_AT/lr2021_AT/build/_sysbuild/sysbuild/images/lr2021_AT-prefix/tmp"
  "C:/Users/27201/Desktop/LR1121_AT/lr2021_AT/build/_sysbuild/sysbuild/images/lr2021_AT-prefix/src/lr2021_AT-stamp"
  "C:/Users/27201/Desktop/LR1121_AT/lr2021_AT/build/_sysbuild/sysbuild/images/lr2021_AT-prefix/src"
  "C:/Users/27201/Desktop/LR1121_AT/lr2021_AT/build/_sysbuild/sysbuild/images/lr2021_AT-prefix/src/lr2021_AT-stamp"
)

set(configSubDirs )
foreach(subDir IN LISTS configSubDirs)
    file(MAKE_DIRECTORY "C:/Users/27201/Desktop/LR1121_AT/lr2021_AT/build/_sysbuild/sysbuild/images/lr2021_AT-prefix/src/lr2021_AT-stamp/${subDir}")
endforeach()
if(cfgdir)
  file(MAKE_DIRECTORY "C:/Users/27201/Desktop/LR1121_AT/lr2021_AT/build/_sysbuild/sysbuild/images/lr2021_AT-prefix/src/lr2021_AT-stamp${cfgdir}") # cfgdir has leading slash
endif()
