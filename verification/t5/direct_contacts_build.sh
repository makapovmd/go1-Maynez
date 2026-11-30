#!/usr/bin/env bash
set -euo pipefail
cd /eval
g++ $(pkg-config --cflags gazebo) -std=c++17 -O2 -fPIC -shared direct_contacts.cpp -o libdirect_contacts.so $(pkg-config --libs gazebo)
sha256sum direct_contacts.cpp libdirect_contacts.so
