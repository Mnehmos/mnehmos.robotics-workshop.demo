"""Vendor the reference robot from an immutable MuJoCo Menagerie revision."""

import hashlib
import json
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from urllib.request import Request, urlopen

REVISION = "71f066ad0be9cd271f7ed58c030243ef157af9f4"
REPOSITORY = "google-deepmind/mujoco_menagerie"
PREFIX = "franka_emika_panda/"
ROOT = Path(__file__).resolve().parents[1] / "sim" / "robots" / "panda"


def fetch(url: str) -> bytes:
    with urlopen(
        Request(url, headers={"User-Agent": "robotics-workshop-demo"}), timeout=60
    ) as response:
        return response.read()


def main() -> None:
    tree = json.loads(
        fetch(f"https://api.github.com/repos/{REPOSITORY}/git/trees/{REVISION}?recursive=1")
    )
    paths = [
        entry["path"]
        for entry in tree["tree"]
        if entry["type"] == "blob"
        and entry["path"].startswith(PREFIX)
        and not entry["path"].endswith((".png", ".jpg"))
    ]

    def download(path: str) -> tuple[str, str]:
        data = fetch(f"https://raw.githubusercontent.com/{REPOSITORY}/{REVISION}/{path}")
        relative = path.removeprefix(PREFIX)
        destination = ROOT / relative
        destination.parent.mkdir(parents=True, exist_ok=True)
        destination.write_bytes(data)
        return relative, hashlib.sha256(data).hexdigest()

    with ThreadPoolExecutor(max_workers=8) as pool:
        checksums = dict(pool.map(download, paths))
    (ROOT / "provenance.json").write_text(
        json.dumps(
            {
                "repository": f"https://github.com/{REPOSITORY}",
                "revision": REVISION,
                "directory": PREFIX.rstrip("/"),
                "license": "Apache-2.0",
                "sha256": checksums,
            },
            indent=2,
        )
        + "\n",
        encoding="utf-8",
    )
    print(f"Vendored {len(checksums)} files at {REVISION}")


if __name__ == "__main__":
    main()
