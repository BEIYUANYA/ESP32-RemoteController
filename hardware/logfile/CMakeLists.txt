idf_component_register(
    SRCS "logfile.c"
    INCLUDE_DIRS "." ".."
    REQUIRES wifi usb_msc sd3078
)
