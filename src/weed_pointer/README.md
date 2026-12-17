# weed_pointer

LAN-accessible smartphone GUI for selecting court cells and sending complete
selection snapshots to a ROS 2 service.

## Layout and selection behavior

- The upper panel labels are `12, 11, 10, 9, 8, 7`.
- The lower panel labels are `6, 5, 4, 3, 2, 1`.
- The lower panel is aligned with the upper panel; area 1 is directly above
  or below area 7 in the same column.
- Every area has its own 3-row by 5-column selection grid (15 cells).
  There are 12 areas and 180 selectable buttons total.
- Each area's cell ID is row-major: 0..4 on the first row, 5..9 on the
  second row, and 10..14 on the third row.
- At most three cells may be selected across all 12 areas. A fourth cell
  cannot be selected until one of the selected cells is cleared.
- Tapping or clearing a cell immediately sends the complete selected state.
- Adjacent area grids have the same thin divider as ordinary internal cell
  boundaries, including the boundary between the two center areas.
- All number-label separators are thick. The heavy outer and center vertical
  strokes continue through the complete cell grids. Cell boundaries inside
  each area remain thin, and individual cell-grid bottom edges are not drawn
  as additional heavy lines.
- A gap separates the upper and lower halves.
- "反対コート" swaps the two halves, moves the labels below each area's grid,
  rotates the labels 180 degrees, maps area IDs between the two halves
  (1<->7, 2<->8, ... 6<->12), and reverses each area's three cell rows.
  Columns inside an area are not reversed.
- The QR code is generated on the PC terminal and saved to
  `~/.ros/weed_pointer/qr.svg`. It is not displayed in the smartphone page.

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

Scan the terminal QR code with the smartphone camera, or open the printed URL.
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

The web node is a ROS 2 service client. A receiving ROS 2 node must offer
this service type at the configured `selection_service_name` (default
`/weed_pointer/set_selection`). Each request is a complete snapshot, not a
toggle command.

The two arrays are paired by index. For example, the third row and fourth
column of area 8 is represented by `selected_area_ids=[8]` and
`selected_cell_ids=[13]` (zero-based row-major index). Area IDs are 1..12;
cell IDs are 0..14.

The service receiver should replace its previous selection state with each
request. A failed/missing service is shown in the web GUI.

## Dice face selection

The controls below the court grid select one face for each side (left and
right). Each side allows exactly one selected face from 1 to 6. Selecting the
currently selected face does nothing; selecting another face replaces the
previous selection for that side.

Partial selections are saved in the PC-side ROS node and restored when the
smartphone page is reloaded. The dice service is called only when both sides
are selected. After that, changing either side sends the new pair. The
opposite-court setting does not affect dice faces.

The dice service interface is:

    weed_pointer/srv/SetDiceFaces

    uint8 left_face
    uint8 right_face
    ---
    bool success
    string message

The default service name is /weed_pointer/set_dice_faces; it can be changed
with the dice_service_name launch argument. The receiver gets both values
in the range 1..6 in a single request. Restoring a saved pair after a page
reload does not automatically resend the service request.

### Local service test receiver

For an end-to-end ROS 2 service test, run this in a second sourced terminal:

```bash
ros2 run weed_pointer selection_receiver_example
```

This test-only receiver logs requests and accepts them. It does not command a
robot or modify any other ROS 2 package.
