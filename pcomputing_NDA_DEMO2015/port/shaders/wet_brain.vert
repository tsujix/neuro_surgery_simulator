#version 120

varying vec3 v_eye_pos;
varying vec3 v_normal;

void main()
{
  vec4 eye_pos = gl_ModelViewMatrix * gl_Vertex;
  v_eye_pos = eye_pos.xyz;
  v_normal = normalize(gl_NormalMatrix * gl_Normal);
  gl_Position = gl_ModelViewProjectionMatrix * gl_Vertex;
}
