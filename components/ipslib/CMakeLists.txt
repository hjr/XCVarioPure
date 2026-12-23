idf_component_register(SRCS "Ili9341.cpp" "IpsCanvas.cpp" "Font.cpp" "Geometry.cpp" "Layer.cpp" "Compositor.cpp" "fonts/font_data.cpp"
                       INCLUDE_DIRS "include"
                       REQUIRES util
                       PRIV_REQUIRES driver log)

target_compile_options(${COMPONENT_LIB} PRIVATE -O2)
