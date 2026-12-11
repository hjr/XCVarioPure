idf_component_register(SRC_DIRS "math" "ft_log"
                       INCLUDE_DIRS "." "ft_log"
                       REQUIRES esp_http_server
                       PRIV_REQUIRES nvs_flash esp_app_format spi_flash esp_rom esp_hw_support log
                       EMBED_FILES "ft_log/ft_report.html"
)

# explicit set C++17 standard for this component
set_target_properties(${COMPONENT_LIB} PROPERTIES
    CXX_STANDARD 17
    CXX_STANDARD_REQUIRED ON
    CXX_EXTENSIONS OFF
)

target_compile_options(${COMPONENT_LIB} PRIVATE -O2)

# using <cmath> etc.
target_link_libraries(${COMPONENT_LIB} PRIVATE m)
