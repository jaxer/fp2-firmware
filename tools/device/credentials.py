"""Create esp32/profiles/secrets.yaml: Wi-Fi login, API encryption key and OTA password."""

import argparse
import base64
import getpass
import json
import secrets

from tools.build.repository import ROOT


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.parse_args(argv)
    path = ROOT / "esp32/profiles/secrets.yaml"
    values = {
        "wifi_ssid": input("Wi-Fi SSID: "),
        "wifi_password": getpass.getpass("Wi-Fi password: "),
        "api_encryption_key": base64.b64encode(secrets.token_bytes(32)).decode(),
        "ota_password": secrets.token_urlsafe(32),
    }
    # Exclusive creation avoids replacing credentials of a device already installed.
    with path.open("x") as stream:
        path.chmod(0o600)
        stream.write("# Private device credentials. Never commit or share.\n")
        for key, value in values.items():
            stream.write(key + ": " + json.dumps(value) + "\n")
    print(
        "Created esp32/profiles/secrets.yaml; keep it private. API key is in that file."
    )


if __name__ == "__main__":
    main()
