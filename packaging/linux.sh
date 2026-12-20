#!/bin/bash
set -eu
stage=$(mktemp -d)
app="$stage/opt/apollo-flight-lab"
mkdir -p "$stage/DEBIAN" "$stage/usr/bin" "$app/bin" dist
chmod 755 "$stage"
cp -r core web *.py "$app/"
cp bin/libapollo.so "$app/bin/"
printf '%s\n' '#!/bin/sh' 'exec python3 -B /opt/apollo-flight-lab/server.py "$@"' > "$stage/usr/bin/apollo-flight-lab"
chmod 755 "$stage/usr/bin/apollo-flight-lab"
cat > "$stage/DEBIAN/control" <<EOF
Package: apollo-flight-lab
Version: 0.1.0
Architecture: $(dpkg --print-architecture)
Depends: python3 (>= 3.10), libc6
Maintainer: GregO1778 <GregO1778@users.noreply.github.com>
Description: Apollo Flight Lab educational mission simulator
EOF
dpkg-deb --root-owner-group --build "$stage" dist/apollo-flight-lab.deb
