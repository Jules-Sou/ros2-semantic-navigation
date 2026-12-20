# Horodatage et repère de l'image source.
std_msgs/Header header

# Dimensions de l'image source en pixels.
uint32 image_width
uint32 image_height

# Objets détectés dans l'image.
DetectedObject[] objects
