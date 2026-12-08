project(SoccerField)

add_library(${PROJECT_NAME}
    field_config_loader.h
    field_config_loader.cpp
    soccerfield.h
    soccerfield.cpp
    soccerfielddefinitions.h
    soccerfielddefinitions.cpp
    soccerfieldinstance.h
    soccerfieldinstance.cpp
)

target_link_libraries(${PROJECT_NAME} utils Boost::filesystem loguru)
target_include_directories(${PROJECT_NAME} PUBLIC .)
target_compile_features(${PROJECT_NAME} PRIVATE cxx_std_20)
