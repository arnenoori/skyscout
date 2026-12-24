# perception

A placeholder for object detection. It is meant to answer every image on `/camera/image_raw` with one made-up "vehicle" on `/detected_objects`, but it crashes on the first image on Jazzy, because it uses field names from an older `vision_msgs`. The launch file does not start it, and the `confidence_threshold` and `model_path` parameters have no effect.
