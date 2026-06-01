#include <GL/glew.h>
#include <GL/glut.h>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <memory>
#include <sstream>
#include <string>
#include <unistd.h>

#include "CollisionManager.h"
#include "FEM.h"
#include "Skull.h"
#include "Spatula.h"

using Eigen::Vector3d;
using std::cerr;
using std::cout;
using std::endl;

namespace {

std::unique_ptr<FEM> brain;
std::unique_ptr<std::Spatula> leftTool;
std::unique_ptr<Skull> skull;
std::unique_ptr<std::CollisionManager> collisionManager;

bool running = true;
bool showWire = false;
unsigned int simStep = 0;
int winWidth = 1280;
int winHeight = 900;
double cameraYaw = std::atan2(-0.20, 0.18);
double cameraPitch = std::asin(0.14 / std::sqrt(0.18 * 0.18 + 0.20 * 0.20 + 0.14 * 0.14));
double cameraDistance = std::sqrt(0.18 * 0.18 + 0.20 * 0.20 + 0.14 * 0.14);
Vector3d cameraTarget(0.0, 0.0, 0.02);
int mouseLastX = 0;
int mouseLastY = 0;
bool leftMouseDown = false;
bool middleMouseDown = false;
bool rightMouseDown = false;
bool spaceKeyDown = false;
bool mousePanMode = false;
int fpsFrameCount = 0;
int fpsLastTimeMs = 0;
double fpsValue = 0.0;
t_Vector3_f toolTranslation(-0.020, 0.015, 0.040);
t_Quaternion_f toolOrientation(std::cos((-20.0 * M_PI / 180.0) / 2.0),
                               0.0,
                               std::sin((-20.0 * M_PI / 180.0) / 2.0),
                               0.0);
GLuint wetShaderProgram = 0;
GLint uBaseColor = -1;
GLint uSpecularColor = -1;
GLint uRoughness = -1;
GLint uWetness = -1;
GLint uSubsurface = -1;
GLint uTime = -1;
GLint uBrainMaterial = -1;

std::string dataPath(const char *relative) {
  return std::string(SURGERY_SIM_DATA_DIR) + "/" + relative;
}

std::string shaderPath(const char *relative) {
  return std::string(SURGERY_SIM_SHADER_DIR) + "/" + relative;
}

void enterLegacyRunDirectory() {
  const std::string releaseDir = dataPath("Release");
  if (chdir(releaseDir.c_str()) != 0) {
    perror(releaseDir.c_str());
    std::exit(EXIT_FAILURE);
  }
}

void stepSimulation() {
  if (!running) return;

  leftTool->CalcPos(toolTranslation, toolOrientation);
  collisionManager->detect();
#ifdef GPGPU
  brain->UstableDispDynamicGpu(0.1);
#else
  brain->UcontactDisplacement(leftTool->Trans);
  brain->UfreeDispDynamic(0.1);
  brain->ContactForce(leftTool->Force);
#endif
  brain->updateDrawData();
  ++simStep;
}

Vector3d cameraOffset() {
  const double cp = std::cos(cameraPitch);
  return Vector3d(cameraDistance * cp * std::cos(cameraYaw),
                  cameraDistance * cp * std::sin(cameraYaw),
                  cameraDistance * std::sin(cameraPitch));
}

Vector3d cameraEye() {
  return cameraTarget + cameraOffset();
}

void applyCamera() {
  const Vector3d eye = cameraEye();
  gluLookAt(eye.x(), eye.y(), eye.z(),
            cameraTarget.x(), cameraTarget.y(), cameraTarget.z(),
            0.0, 0.0, 1.0);
}

void cameraBasis(Vector3d &right, Vector3d &up) {
  const Vector3d eye = cameraEye();
  Vector3d forward = cameraTarget - eye;
  forward.normalize();

  const Vector3d worldUp(0.0, 0.0, 1.0);
  right = forward.cross(worldUp);
  if (right.norm() < 1.0e-9) {
    right = Vector3d(1.0, 0.0, 0.0);
  } else {
    right.normalize();
  }
  up = right.cross(forward);
  up.normalize();
}

std::string readTextFile(const std::string &path) {
  std::ifstream in(path.c_str());
  if (!in) {
    throw std::runtime_error("cannot open shader: " + path);
  }
  std::ostringstream ss;
  ss << in.rdbuf();
  return ss.str();
}

void checkShader(GLuint shader, const std::string &path) {
  GLint ok = GL_FALSE;
  glGetShaderiv(shader, GL_COMPILE_STATUS, &ok);
  if (ok == GL_TRUE) return;

  GLint length = 0;
  glGetShaderiv(shader, GL_INFO_LOG_LENGTH, &length);
  std::string log(static_cast<size_t>(std::max(length, 1)), '\0');
  glGetShaderInfoLog(shader, length, NULL, &log[0]);
  throw std::runtime_error("shader compile failed: " + path + "\n" + log);
}

GLuint compileShader(GLenum type, const std::string &path) {
  const std::string source = readTextFile(path);
  const char *sourcePtr = source.c_str();
  GLuint shader = glCreateShader(type);
  glShaderSource(shader, 1, &sourcePtr, NULL);
  glCompileShader(shader);
  checkShader(shader, path);
  return shader;
}

void checkProgram(GLuint program) {
  GLint ok = GL_FALSE;
  glGetProgramiv(program, GL_LINK_STATUS, &ok);
  if (ok == GL_TRUE) return;

  GLint length = 0;
  glGetProgramiv(program, GL_INFO_LOG_LENGTH, &length);
  std::string log(static_cast<size_t>(std::max(length, 1)), '\0');
  glGetProgramInfoLog(program, length, NULL, &log[0]);
  throw std::runtime_error("shader link failed:\n" + log);
}

void loadWetShader() {
  GLuint vertex = compileShader(GL_VERTEX_SHADER, shaderPath("wet_brain.vert"));
  GLuint fragment = compileShader(GL_FRAGMENT_SHADER, shaderPath("wet_brain.frag"));

  wetShaderProgram = glCreateProgram();
  glAttachShader(wetShaderProgram, vertex);
  glAttachShader(wetShaderProgram, fragment);
  glLinkProgram(wetShaderProgram);
  checkProgram(wetShaderProgram);

  glDeleteShader(vertex);
  glDeleteShader(fragment);

  uBaseColor = glGetUniformLocation(wetShaderProgram, "u_base_color");
  uSpecularColor = glGetUniformLocation(wetShaderProgram, "u_specular_color");
  uRoughness = glGetUniformLocation(wetShaderProgram, "u_roughness");
  uWetness = glGetUniformLocation(wetShaderProgram, "u_wetness");
  uSubsurface = glGetUniformLocation(wetShaderProgram, "u_subsurface");
  uTime = glGetUniformLocation(wetShaderProgram, "u_time");
  uBrainMaterial = glGetUniformLocation(wetShaderProgram, "u_brain_material");
}

void useWetMaterial(float r, float g, float b, float roughness, float wetness,
                    float subsurface, bool brainMaterial) {
  glUseProgram(wetShaderProgram);
  glUniform3f(uBaseColor, r, g, b);
  glUniform3f(uSpecularColor, 0.92f, 0.86f, 0.82f);
  glUniform1f(uRoughness, roughness);
  glUniform1f(uWetness, wetness);
  glUniform1f(uSubsurface, subsurface);
  glUniform1f(uTime, static_cast<float>(simStep) * 0.03f);
  glUniform1i(uBrainMaterial, brainMaterial ? 1 : 0);
}

t_Vector3_f triangleNormal(const t_MatrixX3_f &v, int ia, int ib, int ic) {
  t_Vector3_f a = v.row(ia).transpose();
  t_Vector3_f b = v.row(ib).transpose();
  t_Vector3_f c = v.row(ic).transpose();
  t_Vector3_f n = (b - a).cross(c - a);
  const t_f len = n.norm();
  if (len > 1.0e-12) n /= len;
  return n;
}

t_MatrixX3_f computeVertexNormals(const t_MatrixX3_f &vertices, const t_MatrixX3_i &faces) {
  t_MatrixX3_f normals = t_MatrixX3_f::Zero(vertices.rows(), 3);
  for (int i = 0; i < faces.rows(); ++i) {
    const int ia = faces(i, 0);
    const int ib = faces(i, 1);
    const int ic = faces(i, 2);
    const t_Vector3_f n = triangleNormal(vertices, ia, ib, ic);
    normals.row(ia) += n.transpose();
    normals.row(ib) += n.transpose();
    normals.row(ic) += n.transpose();
  }

  for (int i = 0; i < normals.rows(); ++i) {
    t_Vector3_f n = normals.row(i).transpose();
    const t_f len = n.norm();
    if (len > 1.0e-12) {
      normals.row(i) = (n / len).transpose();
    } else {
      normals.row(i) = t_Vector3_f(0.0, 0.0, 1.0).transpose();
    }
  }
  return normals;
}

void emitVertex(const t_MatrixX3_f &vertices, const t_MatrixX3_f &normals, int index) {
  glNormal3d(normals(index, 0), normals(index, 1), normals(index, 2));
  glVertex3d(vertices(index, 0), vertices(index, 1), vertices(index, 2));
}

void drawTriMesh(const t_MatrixX3_f &vertices, const t_MatrixX3_i &faces) {
  const t_MatrixX3_f normals = computeVertexNormals(vertices, faces);
  glBegin(GL_TRIANGLES);
  for (int i = 0; i < faces.rows(); ++i) {
    const int ia = faces(i, 0);
    const int ib = faces(i, 1);
    const int ic = faces(i, 2);
    emitVertex(vertices, normals, ia);
    emitVertex(vertices, normals, ib);
    emitVertex(vertices, normals, ic);
  }
  glEnd();
}

void drawBrain() {
  useWetMaterial(0.78f, 0.30f, 0.34f, 0.32f, 0.86f, 0.42f, true);
  const bool hasDrawData = brain->drawData.vertex.rows() > 0 && brain->drawData.face.rows() > 0;
  if (hasDrawData) {
    drawTriMesh(brain->drawData.vertex, brain->drawData.face);
  } else {
    drawTriMesh(brain->Pos, brain->Surface);
  }
  glUseProgram(0);
}

void drawRigid(const Rigid &rigid, float r, float g, float b, float shininess) {
  useWetMaterial(r, g, b, 0.55f, shininess > 50.0f ? 0.55f : 0.18f, 0.0f, false);
  drawTriMesh(rigid.Pos, rigid.Surface);
  glUseProgram(0);
}

void drawAxes() {
  glDisable(GL_LIGHTING);
  glLineWidth(2.0f);
  glBegin(GL_LINES);
  glColor3f(1.0f, 0.1f, 0.1f);
  glVertex3d(0, 0, 0);
  glVertex3d(0.08, 0, 0);
  glColor3f(0.1f, 1.0f, 0.1f);
  glVertex3d(0, 0, 0);
  glVertex3d(0, 0.08, 0);
  glColor3f(0.2f, 0.45f, 1.0f);
  glVertex3d(0, 0, 0);
  glVertex3d(0, 0, 0.08);
  glEnd();
  glColor3f(1, 1, 1);
  glEnable(GL_LIGHTING);
}

void drawBitmapText3d(double x, double y, double z, const char *text) {
  glRasterPos3d(x, y, z);
  for (const char *c = text; *c != '\0'; ++c) {
    glutBitmapCharacter(GLUT_BITMAP_HELVETICA_18, *c);
  }
}

void drawBitmapText2d(int x, int y, const std::string &text) {
  glRasterPos2i(x, y);
  for (std::string::const_iterator it = text.begin(); it != text.end(); ++it) {
    glutBitmapCharacter(GLUT_BITMAP_HELVETICA_18, *it);
  }
}

void updateFpsCounter() {
  const int now = glutGet(GLUT_ELAPSED_TIME);
  if (fpsLastTimeMs == 0) {
    fpsLastTimeMs = now;
  }

  ++fpsFrameCount;
  const int elapsed = now - fpsLastTimeMs;
  if (elapsed >= 500) {
    fpsValue = static_cast<double>(fpsFrameCount) * 1000.0 / elapsed;
    fpsFrameCount = 0;
    fpsLastTimeMs = now;
  }
}

void drawFpsOverlay() {
  glUseProgram(0);
  glDisable(GL_LIGHTING);
  glDisable(GL_DEPTH_TEST);

  glMatrixMode(GL_PROJECTION);
  glPushMatrix();
  glLoadIdentity();
  gluOrtho2D(0, winWidth, 0, winHeight);

  glMatrixMode(GL_MODELVIEW);
  glPushMatrix();
  glLoadIdentity();

  std::ostringstream ss;
  ss.setf(std::ios::fixed);
  ss.precision(1);
  ss << "FPS " << fpsValue;

  glColor3f(1.0f, 1.0f, 1.0f);
  drawBitmapText2d(12, winHeight - 24, ss.str());

  glPopMatrix();
  glMatrixMode(GL_PROJECTION);
  glPopMatrix();
  glMatrixMode(GL_MODELVIEW);

  glEnable(GL_DEPTH_TEST);
  glEnable(GL_LIGHTING);
}

void drawOrientationInset() {
  GLint oldViewport[4];
  glGetIntegerv(GL_VIEWPORT, oldViewport);

  glUseProgram(0);
  glViewport(18, 18, 170, 170);
  glClear(GL_DEPTH_BUFFER_BIT);

  glMatrixMode(GL_PROJECTION);
  glPushMatrix();
  glLoadIdentity();
  gluPerspective(32.0, 1.0, 0.01, 10.0);

  glMatrixMode(GL_MODELVIEW);
  glPushMatrix();
  glLoadIdentity();
  const Vector3d insetEye = cameraOffset().normalized() * 0.30;
  gluLookAt(insetEye.x(), insetEye.y(), insetEye.z(), 0.0, 0.0, 0.0, 0.0, 0.0, 1.0);

  glDisable(GL_LIGHTING);
  glDisable(GL_DEPTH_TEST);
  glLineWidth(4.0f);

  const double s = 0.060;
  glBegin(GL_LINES);
  glColor3f(1.0f, 0.10f, 0.10f);
  glVertex3d(0.0, 0.0, 0.0);
  glVertex3d(s, 0.0, 0.0);

  glColor3f(0.10f, 0.85f, 0.18f);
  glVertex3d(0.0, 0.0, 0.0);
  glVertex3d(0.0, s, 0.0);

  glColor3f(0.20f, 0.45f, 1.0f);
  glVertex3d(0.0, 0.0, 0.0);
  glVertex3d(0.0, 0.0, s);
  glEnd();

  glColor3f(1.0f, 0.18f, 0.18f);
  drawBitmapText3d(s * 1.15, 0.0, 0.0, "X");
  glColor3f(0.20f, 1.0f, 0.28f);
  drawBitmapText3d(0.0, s * 1.15, 0.0, "Y");
  glColor3f(0.35f, 0.58f, 1.0f);
  drawBitmapText3d(0.0, 0.0, s * 1.15, "Z");

  glEnable(GL_DEPTH_TEST);
  glEnable(GL_LIGHTING);

  glPopMatrix();
  glMatrixMode(GL_PROJECTION);
  glPopMatrix();
  glMatrixMode(GL_MODELVIEW);
  glViewport(oldViewport[0], oldViewport[1], oldViewport[2], oldViewport[3]);
}

void display() {
  updateFpsCounter();

  glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

  glMatrixMode(GL_MODELVIEW);
  glLoadIdentity();
  applyCamera();

  GLfloat lightPos[] = {0.18f, -0.25f, 0.30f, 1.0f};
  glLightfv(GL_LIGHT0, GL_POSITION, lightPos);

  drawAxes();
  drawBrain();
  drawRigid(*skull, 0.72f, 0.70f, 0.66f, 18.0f);
  drawRigid(*leftTool, 0.82f, 0.84f, 0.86f, 96.0f);
  drawOrientationInset();
  drawFpsOverlay();

  glutSwapBuffers();
}

void reshape(int width, int height) {
  winWidth = std::max(width, 1);
  winHeight = std::max(height, 1);
  glViewport(0, 0, winWidth, winHeight);

  glMatrixMode(GL_PROJECTION);
  glLoadIdentity();
  gluPerspective(38.0, static_cast<double>(winWidth) / winHeight, 0.001, 10.0);
  glMatrixMode(GL_MODELVIEW);
}

void timer(int) {
  stepSimulation();
  glutPostRedisplay();
  glutTimerFunc(30, timer, 0);
}

void keyboard(unsigned char key, int, int) {
  switch (key) {
    case ' ':
      spaceKeyDown = true;
      break;
    case 'p':
    case 'P':
      running = !running;
      cout << (running ? "simulation running" : "simulation paused") << endl;
      break;
    case 'w':
    case 'W':
      showWire = !showWire;
      glPolygonMode(GL_FRONT_AND_BACK, showWire ? GL_LINE : GL_FILL);
      break;
    case 'q':
    case 'Q':
    case 27:
      std::exit(EXIT_SUCCESS);
      break;
    default:
      break;
  }
}

void keyboardUp(unsigned char key, int, int) {
  if (key == ' ') {
    spaceKeyDown = false;
  }
}

void mouseButtonFunc(int button, int state, int x, int y) {
  if (button == 3 && state == GLUT_DOWN) {
    cameraDistance = std::max(0.025, cameraDistance * 0.90);
    glutPostRedisplay();
    return;
  }
  if (button == 4 && state == GLUT_DOWN) {
    cameraDistance = std::min(5.0, cameraDistance * 1.10);
    glutPostRedisplay();
    return;
  }

  if (state == GLUT_DOWN) {
    if (button == GLUT_LEFT_BUTTON) leftMouseDown = true;
    if (button == GLUT_MIDDLE_BUTTON) middleMouseDown = true;
    if (button == GLUT_RIGHT_BUTTON) rightMouseDown = true;
    mouseLastX = x;
    mouseLastY = y;
    const int modifiers = glutGetModifiers();
    mousePanMode = (button == GLUT_MIDDLE_BUTTON) ||
                   (button == GLUT_LEFT_BUTTON && (modifiers & GLUT_ACTIVE_SHIFT));
  } else if (state == GLUT_UP) {
    if (button == GLUT_LEFT_BUTTON) leftMouseDown = false;
    if (button == GLUT_MIDDLE_BUTTON) middleMouseDown = false;
    if (button == GLUT_RIGHT_BUTTON) rightMouseDown = false;
    mousePanMode = middleMouseDown;
  }
}

void mouseMotionFunc(int x, int y) {
  const int dx = x - mouseLastX;
  const int dy = y - mouseLastY;
  mouseLastX = x;
  mouseLastY = y;

  if (leftMouseDown && spaceKeyDown) {
    Vector3d right, up;
    cameraBasis(right, up);
    const double toolScale = cameraDistance * 0.0006;
    const Vector3d delta =
        right * static_cast<double>(dx) * toolScale -
        up * static_cast<double>(dy) * toolScale;
    toolTranslation += t_Vector3_f(delta.x(), delta.y(), delta.z());
    leftTool->CalcPos(toolTranslation, toolOrientation);
  } else if (leftMouseDown && !mousePanMode) {
    cameraYaw -= static_cast<double>(dx) * 0.008;
    cameraPitch += static_cast<double>(dy) * 0.008;
    cameraPitch = std::max(-1.45, std::min(1.45, cameraPitch));
  } else if (middleMouseDown || mousePanMode) {
    Vector3d right, up;
    cameraBasis(right, up);
    const double panScale = cameraDistance * 0.0015;
    cameraTarget -= right * static_cast<double>(dx) * panScale;
    cameraTarget += up * static_cast<double>(dy) * panScale;
  } else if (rightMouseDown) {
    cameraDistance *= std::exp(static_cast<double>(dy) * 0.01);
    cameraDistance = std::max(0.025, std::min(5.0, cameraDistance));
  }

  glutPostRedisplay();
}

void initGl() {
  glewExperimental = GL_TRUE;
  GLenum glewStatus = glewInit();
  if (glewStatus != GLEW_OK) {
    throw std::runtime_error(reinterpret_cast<const char *>(glewGetErrorString(glewStatus)));
  }
  glGetError();

  glClearColor(0.025f, 0.025f, 0.030f, 1.0f);
  glEnable(GL_DEPTH_TEST);
  glEnable(GL_LIGHTING);
  glEnable(GL_LIGHT0);
  glEnable(GL_NORMALIZE);
  glShadeModel(GL_SMOOTH);
  loadWetShader();
  cout << "GLSL wet material shader enabled" << endl;
}

void initSimulation() {
  Eigen::initParallel();
  enterLegacyRunDirectory();

  brain.reset(new FEM("../conf/BrainFFSW01_7375.conf",
                      t_Vector3_f(0.005, 0.0, 0.01),
                      t_Quaternion_f(std::cos(M_PI / 4.0), 0, 0, -std::sin(M_PI / 4.0)),
                      0.9));
  leftTool.reset(new std::Spatula(
      "../Model/spatula_L.msh",
      "../Model/spatula_L_collision_detection2.msh",
      t_Vector3_f(0.03, 0.0, 0.10),
      t_Quaternion_f(std::cos(-M_PI / 8.0), 0, -std::sin(-M_PI / 8.0), 0.0)));
  leftTool->CalcPos(toolTranslation, toolOrientation);
  skull.reset(new Skull("../Model/skulMRI03_Small.msh",
                        t_Vector3_f(0.002, -0.025, 0.039),
                        t_Quaternion_f(std::cos(M_PI / 2.0), 0, 0.0, -std::sin(M_PI / 2.0))));

  cout << "building FEM matrices..." << endl;
  brain->CalcKMatrix();
  brain->CalcMMatrix();
  brain->updateDrawData();

  collisionManager.reset(new std::CollisionManager());
  collisionManager->add(brain.get(), leftTool.get());
}

}  // namespace

int main(int argc, char **argv) {
  try {
    initSimulation();
  } catch (...) {
    cerr << "failed to initialize simulation" << endl;
    return EXIT_FAILURE;
  }

  glutInit(&argc, argv);
  glutInitDisplayMode(GLUT_DOUBLE | GLUT_RGB | GLUT_DEPTH);
  glutInitWindowSize(winWidth, winHeight);
  glutCreateWindow("Brain Surgery Simulation - OpenGL Port");
  initGl();

  glutDisplayFunc(display);
  glutReshapeFunc(reshape);
  glutKeyboardFunc(keyboard);
  glutMouseFunc(mouseButtonFunc);
  glutMotionFunc(mouseMotionFunc);
  glutTimerFunc(30, timer, 0);

  glutKeyboardUpFunc(keyboardUp);
  cout << "keys: hold space for tool move, p pause/resume, w wireframe, q quit" << endl;
  cout << "mouse: left rotate, space+left drag move tool, shift+left/middle pan, right drag or wheel zoom" << endl;
  glutMainLoop();
  return EXIT_SUCCESS;
}
