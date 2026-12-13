### MuJoCo XML မှာ Local PNG (yangon_sim_square.png) ထည့်သုံးပုံ

yangon_sim_square.png ထွက်လာရင် MuJoCo XML (MJCF) ထဲမှာ တိုက်ရိုက် ချိတ်ဆက်ပြီး offline simulation run နိုင်ပါတယ် (Square side = 6186.995 m → half-size = 3093.4975 m):

```xml
<mujoco model="yangon_drone_sim">
  <asset>
    <texture name="yangon_map_tex" type="2d" file="yangon_sim_square.png"/>
    <material name="yangon_map_mat" texture="yangon_map_tex"
              texrepeat="1 1" texuniform="false"
              reflectance="0.0" specular="0.05" shininess="0.05"/>
  </asset>

  <worldbody>
    <light pos="0 0 600" dir="0 0 -1" directional="true"/>
    <geom name="yangon_ground" type="plane"
          pos="0 0 0" size="3093.4975 3093.4975 0.1"
          material="yangon_map_mat"/>
  </worldbody>
</mujoco>
```
### rom_geo_mujoco.py

ဒီ Python code ကို ကိုယ့် project ထဲမှာ coordinate converter module အဖြစ် သိမ်းပြီး MuJoCo simulation ထဲကနေ import ခေါ်သုံးနိုင်ပါတယ်။

#### 1. Code အပိုင်းတစ်ခုချင်းစီရဲ့ အလုပ်လုပ်ပုံ
Constants (ORIGIN_LAT, ORIGIN_LON, WGS84_*):

ORIGIN_LAT, ORIGIN_LON က South Oakkalapa Pagoda နဲ့ ShweDagon Pagoda ကြား Square ရဲ့ အလယ်ဗဟို (16.835360134668186, 96.16593157524399) ဖြစ်ပြီး MuJoCo world ရဲ့ (x=0, y=0) အဖြစ် သတ်မှတ်ထားပါတယ်။

WGS84_A, WGS84_F, WGS84_E2 က ကမ္ဘာလုံးကို sphere သက်သက်မဟုတ်ဘဲ ဝင်ရိုးစွန်းပြားတဲ့ WGS84 ellipsoid ပုံစံအတိုင်း တွက်ဖို့ သုံးတဲ့ ကိန်းသေတွေ ဖြစ်ပါတယ်။

meters_per_degree_wgs84(lat_deg):

ပေးထားတဲ့ latitude (lat_deg) နေရာမှာ Latitude 1° ဘယ်နှစ်မီတာ (m_lat) နဲ့ Longitude 1° ဘယ်နှစ်မီတာ (m_lon) ရှိလဲဆိုတာ တွက်ပေးပါတယ်။ (cos_lat ပါဝင်တဲ့အတွက် equator ကနေ ဝေးလေ longitude 1° ရဲ့ meter အကွာအဝေး တိုလေ ဖြစ်တာကို မှန်မှန်ကန်ကန် ညှိပေးပါတယ်။)

latlon_to_mujoco_xy(lat, lon, ...):

GPS / Map က (lat, lon) ကို MuJoCo local meter (x_east, y_north) အဖြစ် ပြောင်းပေးပါတယ်။

+x = အရှေ့ (East) / -x = အနောက် (West)

+y = မြောက် (North) / -y = တောင် (South)

mujoco_xy_to_latlon(x_east, y_north, ...):

ပြောင်းပြန်အားဖြင့် MuJoCo ထဲက local (x, y) meter position ကို (lat, lon) coordinate အဖြစ် ပြန်ပြောင်းပေးပါတယ်။

#### 2. ဘယ်လို သိမ်းပြီး ဘယ်လို ခေါ်သုံးရမလဲ
##### အဆင့် (၁) - geo_mujoco.py ဖိုင်အဖြစ် သိမ်းပါ
အထက်က code ကို geo_mujoco.py ဆိုတဲ့ ဖိုင်နာမည်နဲ့ ကိုယ့် simulation folder ထဲမှာ သိမ်းထားပါ (အပို package မလိုဘဲ Python standard library math ပဲ သုံးပါတယ်)။

##### အဆင့် (၂) - အခြား Python script / controller ထဲမှာ Import ပြီး သုံးပါ

```python
from rom_geo_mujoco import latlon_to_mujoco_xy, mujoco_xy_to_latlon

# ၁။ ဘုရား (သို့မဟုတ် waypoint) တစ်ခုရဲ့ Lat/Lon ကို MuJoCo (x, y) meters သို့ ပြောင်းခြင်း
pagoda_lat, pagoda_lon = 16.807570902636108, 96.14577769879806  # ShweDagon
target_x, target_y = latlon_to_mujoco_xy(pagoda_lat, pagoda_lon)
print(f"MuJoCo target (x, y): ({target_x:.2f} m, {target_y:.2f} m)")

# Drone target position [x, y, z_altitude_m]
drone_goal_xyz = [target_x, target_y, 120.0]

# ၂။ MuJoCo ထဲက drone position (x, y) ကို Lat/Lon ပြန်ကြည့်ခြင်း
cur_lat, cur_lon = mujoco_xy_to_latlon(target_x, target_y)
print(f"Back to Lat/Lon: {cur_lat:.8f}, {cur_lon:.8f}")
```