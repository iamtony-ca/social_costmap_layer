# social_costmap_layer

A Nav2 costmap2d plugin that implements **Kirby's Asymmetric Gaussian Function (AGF)** for proxemics-based social cost around humans. Instead of treating people as hard obstacles, the robot perceives a smooth discomfort field around each person — egg-shaped, oriented with the human's facing direction, and scaled by social comfort zones.

![Social Costmap Layer](docs/screenshot.png)

---

## How it works

For each detected human, the plugin computes a 2D discomfort field using the AGF from [Kirby 2010], parameterized as described in [Ribeiro & Macharet 2025]:

- **σ_h = 0.5 m** — front reach  
- **σ_s = 2/3 σ_h** — lateral reach  
- **σ_r = 1/2 σ_h** — rear reach  
- **v = 1.0 m/s** — velocity elongation applied even for static humans  

The discomfort value ∈ [0, 1] is mapped to Nav2 cost ∈ [0, 252], keeping the layer below lethal (254) and inscribed (253) thresholds so the planner avoids high-cost cells but can still pass through if no other path exists.

Human poses are consumed from a `geometry_msgs/PoseArray` topic, making the layer compatible with both static and dynamic humans as long as something publishes their poses.

---

## Dependencies

- ROS2 Humble  
- `nav2_costmap_2d`  
- `geometry_msgs`  
- `pluginlib`  

---

## Installation

```bash
# clone or copy into your workspace src
cd <your_ws>/src
git clone <this_repo>   # or copy the social_costmap_layer folder

# build
cd <your_ws>
colcon build --packages-select social_costmap_layer
source install/setup.bash
```

---

## Publishing human poses

The plugin subscribes to a `geometry_msgs/PoseArray` topic. Any node that publishes human detections in that format works. 

---

## Nav2 configuration

Add `social_layer` to your costmap plugins in `navigation.yaml`. Place it **after** `inflation_layer` so the Gaussian shape is not overwritten by uniform inflation:

```yaml
local_costmap:
  local_costmap:
    ros__parameters:
      plugins: ["voxel_layer", "inflation_layer", "social_layer"]
      social_layer:
        plugin: "social_costmap_layer/SocialCostmapLayer"
        enabled: true
        humans_topic: "/humans/poses"
        sigma_h: 0.5
        sigma_s: 0.333
        sigma_r: 0.25
        velocity: 1.0

global_costmap:
  global_costmap:
    ros__parameters:
      plugins: ["static_layer", "obstacle_layer", "inflation_layer", "social_layer"]
      social_layer:
        plugin: "social_costmap_layer/SocialCostmapLayer"
        enabled: true
        humans_topic: "/humans/poses"
        sigma_h: 0.5
        sigma_s: 0.333
        sigma_r: 0.25
        velocity: 1.0
```

> **Important:** `social_layer` must come **after** `inflation_layer` in the plugins list. If placed before, the inflation layer will overwrite the Gaussian shape with a uniform rectangular cost field.

---

## Parameters

| Parameter | Type | Default | Description |
|---|---|---|---|
| `enabled` | bool | `true` | Enable/disable the layer |
| `humans_topic` | string | `/humans/poses` | PoseArray topic with human poses |
| `sigma_h` | double | `0.5` | Front Gaussian variance (m) |
| `sigma_s` | double | `0.333` | Side Gaussian variance (m) |
| `sigma_r` | double | `0.25` | Rear Gaussian variance (m) |
| `velocity` | double | `1.0` | Velocity elongation factor |

---

## Tuning

To make the robot more strongly avoid personal space, increase the cost scale in `social_costmap_layer.cpp`:

```cpp
// default — soft avoidance
return static_cast<unsigned char>(gauss * 252.0);

// stronger avoidance — mark inner zone as inscribed
if (gauss > 0.8) return nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE; // 253
if (gauss > 0.3) return static_cast<unsigned char>(gauss * 252.0);
return 0;
```

AGF parameters follow the values from Kirby [2010] for a stationary individual. Increasing `sigma_h` or `velocity` grows the egg forward; increasing `sigma_s` widens it laterally.

---

## Visualization

In RViz2, add a **Map** display and set the topic to:
- `/local_costmap/costmap` — for local planner view  
- `/global_costmap/costmap` — for global planner view  

You should see egg-shaped cost blobs oriented with each human's facing direction. Color interpretation (default RViz costmap scheme):

| Color | Cost | Meaning |
|---|---|---|
| Cyan/light blue | 0 | Free |
| Green | 1–127 | Low discomfort (Gaussian tail) |
| Blue | 128–252 | High discomfort (Gaussian peak) |
| Purple | 253 | Inscribed |
| Red | 254 | Lethal |

---

## References

- R. Kirby, *Social Robot Navigation*, PhD Dissertation, CMU, 2010.  
- C. C. G. Ribeiro and D. G. Macharet, *Beyond the Plane: A 3D Representation of Human Personal Space for Socially-Aware Robotics*, IEEE RO-MAN 2025.