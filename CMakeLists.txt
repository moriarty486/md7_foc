# The following lines of boilerplate have to be in your project's
# CMakeLists in this exact order for cmake to work correctly
cmake_minimum_required(VERSION 3.16)


include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(app-template)

# Board B never mounts a filesystem.  This machine's IDF is patched for
# exFAT + GPT (Board C needs it, see ml_synth_sampler_example/README.md),
# and that exFAT code needs long-filename support, which this project does
# not enable — pin FatFs back to its FAT-only/32-bit-LBA configuration.
# (idf_build_set_property takes one value per call, hence two lines.)
idf_build_set_property(COMPILE_OPTIONS "-DFF_FS_EXFAT=0" APPEND)
idf_build_set_property(COMPILE_OPTIONS "-DFF_LBA64=0" APPEND)
