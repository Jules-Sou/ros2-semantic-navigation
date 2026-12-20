# Identifiant de classe dans le modèle YOLO.
int32 class_id

# Nom de la classe détectée.
string class_name

# Score de confiance compris entre 0 et 1.
float32 confidence

# Boîte englobante en pixels : x_min, y_min, x_max, y_max.
float32 xmin
float32 ymin
float32 xmax
float32 ymax

# Distance en mètres ; NaN si elle n'est pas encore estimée.
float32 distance

# Identifiant de suivi ; -1 si aucun suivi n'est disponible.
int32 track_id
