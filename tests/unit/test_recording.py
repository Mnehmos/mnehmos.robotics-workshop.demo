from workshop.recording import recording_path


def test_recording_names_follow_the_contract_and_never_overwrite(tmp_path):
    first = recording_path(tmp_path, "001", 7)
    assert first.name == "record-7.mp4"
    assert recording_path(tmp_path, "002", 7).name == "record-002-7.mp4"

    first.write_bytes(b"take one")
    second = recording_path(tmp_path, "001", 7)
    assert second.name == "record-7-take2.mp4"
    assert first.read_bytes() == b"take one"
