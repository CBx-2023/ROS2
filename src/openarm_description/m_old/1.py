import re
import os

# 输入文件 (你刚才提供的那个文件内容)
input_file = 'openarm_sim.urdf'
# 输出文件 (清洗后的最终版)
output_file = 'openarm_flat.urdf'

print(f"正在读取 {input_file} ...")

with open(input_file, 'r') as f:
    content = f.read()

# --- 核心处理函数 ---
def rewrite_mesh_path(match):
    # 1. 获取原始完整路径 (例如: package://.../link0.dae)
    original_path = match.group(1)
    
    # 2. 提取纯文件名 (例如: link0.dae)
    filename = os.path.basename(original_path)
    
    # 3. 去掉后缀，只留名字 (例如: link0)
    name_only, _ = os.path.splitext(filename)
    
    # 4. 组装新路径: meshes/urdf/ + 名字 + .stl
    # 你的文件都在 meshes/urdf 下，且统一为 stl
    new_path = f"meshes/urdf/{name_only}.stl"
    
    print(f"替换: {filename} -> {new_path}")
    return f'filename="{new_path}"'

# --- 执行替换 ---
# 正则匹配所有的 filename="..."
content = re.sub(r'filename="([^"]+)"', rewrite_mesh_path, content)

# --- 确保 MuJoCo 标签配置正确 ---
# 我们把 meshdir 改为 "."，因为我们在 filename 里已经写了完整的相对路径
if "<compiler" in content:
    content = re.sub(r'meshdir="[^"]+"', 'meshdir="."', content)
else:
    # 如果没有，插入一个简单的配置
    mujoco_config = """
  <mujoco>
    <compiler meshdir="." balanceinertia="true" discardvisual="false" />
  </mujoco>
</robot>"""
    content = content.replace("</robot>", mujoco_config)

# --- 保存 ---
with open(output_file, 'w') as f:
    f.write(content)

print("="*30)
print(f"处理完成！生成文件: {output_file}")
print(f"现在所有路径都已指向: meshes/urdf/*.stl")
print("="*30)