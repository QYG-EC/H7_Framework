set(PROJECT_STUBS "${BSP_ROOT}/Tests/Boundary/stubs")

add_executable(dob_adrc_eso_boundary
    dob_adrc_eso_boundary.cpp
    ${ALGORITHM}/DOB/alg_dob.cpp
    ${ALGORITHM}/ADRC/alg_adrc.cpp
    ${ALGORITHM}/ESO/alg_eso.cpp
    ${ALGORITHM}/Basic/alg_basic.cpp)
target_include_directories(dob_adrc_eso_boundary PRIVATE
    ${PROJECT_STUBS}
    ${ALGORITHM}/Basic ${ALGORITHM}/DOB ${ALGORITHM}/ADRC ${ALGORITHM}/ESO)
add_test(NAME dob_adrc_eso_boundary COMMAND dob_adrc_eso_boundary)
