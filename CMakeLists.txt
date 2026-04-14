cmake_minimum_required(VERSION 3.20)
project(algorytmy)

set(CMAKE_CXX_STANDARD 20)

set(GUROBI_DIR "C:/gurobi1301/win64")
include_directories("${GUROBI_DIR}/include")

add_executable(FlowShopOptimization main.cpp)

if(MSVC)
    # Wersja md pasuje do standardowego trybu CLion (Dynamic Runtime)
    target_link_libraries(FlowShopOptimization
            "C:/gurobi1301/win64/lib/gurobi_c++md2017.lib"
            "C:/gurobi1301/win64/lib/gurobi130.lib"
    )
    # To wyciszy błędy o dublowaniu symboli w bibliotekach standardowych
    set_target_properties(FlowShopOptimization PROPERTIES LINK_FLAGS "/NODEFAULTLIB:LIBCMT")
endif()