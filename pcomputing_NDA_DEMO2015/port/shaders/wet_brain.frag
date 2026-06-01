#version 120

uniform vec3 u_base_color;
uniform vec3 u_specular_color;
uniform float u_roughness;
uniform float u_wetness;
uniform float u_subsurface;
uniform float u_time;
uniform int u_brain_material;

varying vec3 v_eye_pos;
varying vec3 v_normal;

float hash(vec3 p)
{
  return fract(sin(dot(p, vec3(17.1, 31.7, 47.3))) * 43758.5453123);
}

void main()
{
  vec3 n = normalize(v_normal);
  vec3 v = normalize(-v_eye_pos);
  vec3 l = normalize(vec3(gl_LightSource[0].position.xyz) - v_eye_pos);
  vec3 h = normalize(l + v);

  float ndotl = max(dot(n, l), 0.0);
  float ndotv = max(dot(n, v), 0.0);
  float ndoth = max(dot(n, h), 0.0);

  float tissue_variation = hash(floor(v_eye_pos * 180.0 + vec3(u_time * 0.08))) - 0.5;
  vec3 base = u_base_color * (1.0 + 0.06 * tissue_variation);

  float fresnel = pow(1.0 - ndotv, 5.0);
  float shininess = mix(18.0, 150.0, clamp(u_wetness, 0.0, 1.0)) / max(u_roughness, 0.08);
  float spec = pow(ndoth, shininess) * ndotl;
  float broad_spec = pow(ndoth, 18.0) * ndotl;
  float back_scatter = pow(max(dot(-l, n), 0.0), 2.0) * u_subsurface;

  vec3 ambient = base * 0.20;
  vec3 diffuse = base * ndotl * 0.78;
  vec3 subsurface = base * vec3(1.0, 0.34, 0.28) * back_scatter * 0.35;
  vec3 clearcoat = u_specular_color * (spec * 0.85 + broad_spec * 0.18 + fresnel * 0.22) * u_wetness;

  vec3 color = ambient + diffuse + subsurface + clearcoat;

  if (u_brain_material == 0) {
    color = ambient + diffuse + u_specular_color * spec * 0.35;
  }

  gl_FragColor = vec4(color, 1.0);
}
