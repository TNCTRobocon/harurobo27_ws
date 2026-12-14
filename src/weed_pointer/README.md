# weed_pointer

LAN-accessible smartphone GUI for selecting court cells and sending complete
selection snapshots to a ROS 2 service.

## Layout and selection behavior

- The upper panel labels are `12, 11, 10, 9, 8, 7`.
- The lower panel labels are `6, 5, 4, 3, 2, 1`.
- The lower panel is shifted right by one label-column width.
- Each panel has a 3-row by 6-column selection grid (18 cells).
- A label is a column heading; the three buttons underneath it are its
  vertical cell positions. There are 36 selectable buttons in total.
- Number labels are not buttons. Tapping a cell toggles it and immediately
  sends the complete selected state.
- The thick outer/center vertical strokes continue from the label row to the
  bottom of the cell grid. The horizontal header separators and panel edges
  are also thick.
- "反対コート" vertically mirrors the two panels, swaps their offsets, maps
  area IDs between the two halves (1<->7, 2<->8, ... 6<->12), and reverses
  each area's three vertical cell indices (0<->2). The transformed coordinates
  are sent to ROS 2 along with `opposite_court=true`.

## Install dependencies

On Ubuntu 24.04 / ROS 2 Jazzy:

```bash
sudo apt update
sudo apt install python3-fastapi python3-uvicorn python3-qrcode
```

The same dependencies are declared in `package.xml` for rosdep.

## Build

```bash
cd ~/harurobo27_ws
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-select weed_pointer
source install/setup.bash
```

## Run

Start the node:

```bash
ros2 launch weed_pointer weed_pointer.launch.py
```

The terminal prints the LAN URL and an ASCII QR code. The QR image is also
saved to:

```
~/.ros/weed_pointer/qr.svg
```

Scan the QR code with the smartphone camera, or open the printed URL manually.
The web server listens on `0.0.0.0:8080` by default.

Example overrides:

```bash
ros2 launch weed_pointer weed_pointer.launch.py \
  web_port:=8081 \
  advertise_ip:=192.168.1.10 \
  selection_service_name:=/weed_pointer/set_selection
```

The smartphone and PC must be on a mutually reachable LAN. Permit inbound TCP
traffic on the selected port in the PC firewall. Do not expose this
unauthenticated control page directly to the public internet.

## ROS 2 service contract

This package provides the interface:

```text
weed_pointer/srv/SetSelection

bool opposite_court
uint8[] selected_area_ids
uint8[] selected_cell_ids
---
bool success
string message
```

The web node is a **ROS 2 service client**. A receiving ROS 2 node must offer
this service type at the configured `selection_service_name` (default
`/weed_pointer/set_selection`). Each request is a complete snapshot, not a
toggle command; this prevents duplicate network deliveries from toggling a
cell twice.

The two arrays are paired by index. For example, area 8 / cell row 2 is
represented by `selected_area_ids=[8]` and `selected_cell_ids=[2]`.
Area IDs are 1..12; cell IDs are 0..2.

The service receiver should apply the selection as a replacement of its
previous state. A failed/missing service is shown in the web GUI; the local
selection remains visible until the page is reloaded.

### Local service test receiver

For an end-to-end connection test, run this in a second sourced terminal:

```bash
ros2 run weed_pointer selection_receiver_example
```

This test-only receiver logs selection requests and accepts them. It does not
command a robot or modify any other ROS 2 package.
