idf_component_register(
    SRCS "pca9555.c"
    INCLUDE_DIRS "." ".."
    REQUIRES i2c
    PRIV_REQUIRES driver
)