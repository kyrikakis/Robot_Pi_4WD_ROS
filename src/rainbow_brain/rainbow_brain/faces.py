"""What the Hailo face recognition's save_face answered (no ROS, so it can be tested).

Its node does not use the codes in SaveGalleryItem.srv's comment: it answers 1
for all three "already known" cases and tells them apart only in the message
(hailo_tappas_ros2 face_recognition_node.py, add_face_callback):
  0 "Person added"
  1 "Similar embedding found with the same id ..."      this face, this name
  1 "Similar embedding found with different id ..."     this face, another name
  1 "The id exists with distant embedding(s) ..."       this name, another-looking face
  2 multiple faces, 3 no face, 4 error

append=true adds the face to an existing name, but with a face close to someone
else's it renames that person: use it only after 'distant' (embeddings_gallery.py
append_new_item).
"""


def save_outcome(result, message):
    """'added', 'same', 'other_name', 'distant', 'many', 'none' or 'error'."""
    text = (message or '').lower()
    if result == 0:
        return 'added'
    if result == 1:
        if 'distant' in text:
            return 'distant'
        if 'different id' in text:
            return 'other_name'
        return 'same'
    return {2: 'many', 3: 'none'}.get(result, 'error')


def detection_count(raw):
    """Detections in a serialized vision_msgs/Detection2DArray (CDR), or None if unreadable.

    The Hailo publishes one array per camera frame (15 Hz), nearly always empty;
    counting from the bytes skips decoding those. Layout: 4-byte encapsulation
    header (byte 1: 1 little-endian, 0 big-endian), stamp (sec, nanosec: 8 bytes),
    frame_id (uint32 length with the NUL, the bytes), padding to 4 within the body,
    then the detections' uint32 count.
    """
    if len(raw) < 16 or raw[1] not in (0, 1):
        return None
    order = 'little' if raw[1] == 1 else 'big'
    length = int.from_bytes(raw[12:16], order)
    offset = 16 + length
    offset += -(offset - 4) % 4
    if offset + 4 > len(raw):
        return None
    return int.from_bytes(raw[offset:offset + 4], order)
