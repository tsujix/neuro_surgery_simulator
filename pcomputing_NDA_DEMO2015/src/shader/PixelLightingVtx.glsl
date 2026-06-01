/* !!GLSL */
#version 120

varying vec4 eposition;
varying vec3 normal;
varying vec3 diffuseColor;
varying vec3 specularColor;
varying vec3 emissiveColor;
varying vec3 ambientColor;
varying float shininess;

mat3 m3( mat4 m )
{
mat3 result;

result[0][0] = m[0][0]; 
result[0][1] = m[0][1]; 
result[0][2] = m[0][2]; 


result[1][0] = m[1][0]; 
result[1][1] = m[1][1]; 
result[1][2] = m[1][2]; 

result[2][0] = m[2][0]; 
result[2][1] = m[2][1]; 
result[2][2] = m[2][2]; 

return result;
}

void main()
{
  // Position in clip space
  gl_Position = gl_ModelViewProjectionMatrix * gl_Vertex;

  // Position in eye space
    eposition = gl_ModelViewMatrix * gl_Vertex;

  // Normal in eye space
    normal = m3(gl_ModelViewMatrix) * gl_Normal;

  // Retrieves diffuse, specular emissive, and ambient color from the OpenGL state.
    diffuseColor = vec3(gl_FrontMaterial.diffuse);
    specularColor = vec3(gl_FrontMaterial.specular);
    emissiveColor = vec3(gl_FrontMaterial.emission);
    ambientColor = vec3(gl_FrontMaterial.ambient);
    shininess = gl_FrontMaterial.shininess;
    
    
}