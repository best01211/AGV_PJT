# Twin protocol v1

The contract between the navigation process (server) and any viewer (UE plugin,
web viewer). A viewer cannot tell whether the server is driving the simulator or
the real robot, except through the `source` field.

## Transport

- WebSocket, text frames, one JSON object per frame.
- The navigation process is the server: `ws://<host>:<port>/`, default port 8765.
- Viewers connect as clients and should reconnect automatically, every 2 seconds.
- Several viewers may be connected at once. All receive the same data, and a
  command from any of them takes effect.
- Losing the connection does not stop the robot. It finishes its current goal
  and keeps its own safety stop. Viewers are never part of the safety chain.
- Requests carrying an `Origin` header must come from the same hostname as the
  `Host` header, which must be `localhost` or an IP address. Otherwise the server
  answers 403. `Origin` may be a bare hostname as well as a URL. Requests with no
  `Origin` are always accepted, whatever their `Host`. In practice: connect to
  `localhost` or an IP address, not a DNS name.
- If a client offers a subprotocol, the server confirms the first one offered. The
  protocol itself defines none, and this document is its only version marker.

## Coordinates

All positions are in the **map frame**: metres, right-handed, x right, y up when
the map image is viewed normally, `yaw` in radians counter-clockwise from +x.

Unreal is centimetres and left-handed, so a UE client converts like this, where
`A` is the location and yaw of the actor that represents the map origin:

```
offset     = rotate_about_z((100 * x, -100 * y), A.yaw)
ue_xy      = A.xy + offset
ue_z       = A.z
ue_yaw_deg = A.yaw - degrees(yaw)

(a, b) = rotate_about_z(ue_xy - A.xy, -A.yaw)
x = a / 100
y = -b / 100
```

The rotation is about the actor, in Unreal's sense of yaw. With `A.yaw = 0` this
reduces to `ue_x = A.x + 100 * x` and `ue_y = A.y - 100 * y`.

Cross-check: map point (1.0, 2.0) with yaw +90 degrees (facing map +y) and an
actor at the UE origin becomes UE (100, -200) with yaw -90 degrees, which faces
UE -Y. Moving forward 1 m reaches map (1.0, 3.0), which is UE (100, -300).

## Server to viewer

### `map`

Sent once, immediately after each connection, before any `status`.

```json
{
  "type": "map",
  "resolution_m": 0.05,
  "origin_xy_m": [0.0, 0.0],
  "width": 100,
  "height": 100,
  "occupied_runs": [[0, 0, 100], [0, 1, 100], [49, 2, 2]]
}
```

- `width`, `height`: size in cells. Cell `(cx, cy)` has `cy = 0` at the bottom.
- `occupied_runs`: horizontal runs `[cx, cy, length]` of occupied cells.
  A run covers map x from `origin_x + cx * res` to `origin_x + (cx + length) * res`
  and map y from `origin_y + cy * res` to `origin_y + (cy + 1) * res`.
- Render one box per run. Do not expand a run into one box per cell.
- The size is unbounded and grows with the map. A 100 x 100 map is a few kilobytes.
  A client with a receive limit must allow for the maps it will be used with.
- Unknown cells count as occupied, so they appear in the runs too.

### `status`

Sent at about 5 Hz, whether or not anything changed.

```json
{
  "type": "status",
  "source": "sim",
  "t": 12.3,
  "state": "DRIVE",
  "reason": null,
  "pose": {"x": 1.2, "y": 0.8, "yaw": 1.57},
  "goal": [4.3, 0.6],
  "path": [[1.2, 0.8], [2.3, 3.2], [4.3, 0.6]],
  "obstacles": [{"x": 2.5, "y": 3.4, "r": 0.15}],
  "replans": 1,
  "truth": {"pose": {"x": 1.21, "y": 0.79, "yaw": 1.55},
            "obstacles": [{"x": 2.5, "y": 3.4, "r": 0.25}],
            "collisions": 0}
}
```

| Field | Meaning |
|---|---|
| `source` | `"sim"` or `"real"` |
| `t` | Seconds on the server's clock. Only differences are meaningful. |
| `state` | `IDLE`, `PLANNING`, `ROTATE`, `DRIVE`, `RELOCALIZE`, `OBSTACLE_STOP`, `OBSTACLE_SWEEP`, `BACKUP`, `ARRIVED` or `FAILED`. Treat an unknown state as just a label. |
| `reason` | Why it ended, or `null`: `goal_blocked`, `no_path`, `localization_lost`, `too_many_replans`, `timeout` |
| `pose` | Estimated pose, or `null` before the first localization |
| `goal` | `[x, y]`, or `null` when there is none |
| `path` | Remaining plan as `[x, y]` points, possibly empty |
| `obstacles` | Temporary obstacles the robot has detected and remembers. `r` is a radius in metres. |
| `replans` | Replans used for the current goal |
| `truth` | Simulator only, absent on the real robot. Ground truth for debugging. When present, it has all three of its fields, with `r` as above. |

Every field in the table except `truth` is always present in a `status` message.
`reason`, `pose` and `goal` can be `null`. Viewers must ignore fields they do not
recognise, and must treat `truth` as optional.

### `error`

Sent only to the viewer whose command was rejected. Its other data is unaffected.

```json
{"type": "error", "message": "goal needs numeric x and y"}
```

A goal that is well-formed but impossible (on a wall, unreachable) is not an
`error`. It is accepted and reported through `status` as `FAILED` with a `reason`.

## Viewer to server

```json
{"type": "goal", "x": 4.3, "y": 0.6}
```

Sets a new goal, replacing any current goal.

```json
{"type": "cancel"}
```

Stops the robot and clears the goal. State becomes `IDLE`.

A viewer's message larger than 64 KiB closes its connection. This limit applies
only in this direction, not to `map`.
