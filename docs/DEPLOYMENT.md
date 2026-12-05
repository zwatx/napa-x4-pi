# Deploy from wheels

Prepare the wheelhouse on a connected Linux machine with the **same architecture and Python version** as the
target. For a Pi 5 running Raspberry Pi OS 64-bit with Python 3.13, use an AArch64 Linux machine with Python 3.13.
The target needs Python with `venv`, systemd, and a service account with sudo for registration.

```sh
python3 -m venv .build-venv
.build-venv/bin/python -m pip install build
.build-venv/bin/python -m build
# Use an empty wheelhouse and the wheel from this build.
.build-venv/bin/python -m pip download --only-binary=:all: -d wheelhouse 'dist/napa_x4_pi-0.3.0-py3-none-any.whl[nt]'
(cd wheelhouse && sha256sum -- *.whl > SHA256SUMS)
```

Copy the whole `wheelhouse` directory to the Pi. Install as the account that should run the service.

```sh
(cd wheelhouse && sha256sum -c SHA256SUMS)
python3 -m venv .venv-x4tags-0.3.0
.venv-x4tags-0.3.0/bin/python -m pip install --no-index --find-links wheelhouse \
    'wheelhouse/napa_x4_pi-0.3.0-py3-none-any.whl[nt]'
.venv-x4tags-0.3.0/bin/python -m pip check
bash .venv-x4tags-0.3.0/share/napa-x4-pi/deploy/install.sh --installed .venv-x4tags-0.3.0
journalctl -u x4tags -f
```

The installer checks the existing `/etc/x4tags.toml` before registering the unit. On a first install it copies
the example there. Set the mount, field layout and outputs for the robot, then check the configured service
from the same directory you ran the installer in.

```sh
.venv-x4tags-0.3.0/bin/x4tags --config /etc/x4tags.toml --check-config
sudo systemctl restart x4tags
```

Install updates into a new virtual environment and keep the previous one until the new service runs as expected.
When replacing an existing install, save its unit before running the registration command.

```sh
sudo cp /etc/systemd/system/x4tags.service /etc/systemd/system/x4tags.service.previous
```

To roll back, restore the old unit and reload systemd. The old unit still points to the previous environment.

```sh
sudo cp /etc/systemd/system/x4tags.service.previous /etc/systemd/system/x4tags.service
sudo systemctl daemon-reload
sudo systemctl restart x4tags
```

To remove the unit, run the installer with `--uninstall`. It keeps the settings file and virtual environment.

The service wheelhouse contains the resolved Python dependencies. The separate [SDK diagnostic](../sdk/README.md)
uses the `sdk` extra and a native helper built on the target against an extracted Insta360 Camera SDK.
