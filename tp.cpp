// -------------------------------------------
// gMini : a minimal OpenGL/GLUT application
// for 3D graphics.
// Copyright (C) 2006-2008 Tamy Boubekeur
// All rights reserved.
// -------------------------------------------

// -------------------------------------------
// Disclaimer: this code is dirty in the
// meaning that there is no attention paid to
// proper class attribute access, memory
// management or optimisation of any kind. It
// is designed for quick-and-dirty testing
// purpose.
// -------------------------------------------

#include <iostream>
#include <fstream>
#include <vector>
#include <algorithm>
#include <string>
#include <cstdio>
#include <cstdlib>

#include <algorithm>
#include <GL/glut.h>
#include <float.h>
#include "src/Vec3.h"
#include "src/Camera.h"
#include "src/jmkdtree.h"
#include <cmath> 



std::vector< Vec3 > positions;
std::vector< Vec3 > normals;

std::vector< Vec3 > positions2;
std::vector< Vec3 > normals2;

std::vector<Vec3> meshVerts;
std::vector<unsigned int> meshTris;

// -------------------------------------------
// OpenGL/GLUT application code.
// -------------------------------------------

static GLint window;
static unsigned int SCREENWIDTH = 640;
static unsigned int SCREENHEIGHT = 480;
static Camera camera;
static bool mouseRotatePressed = false;
static bool mouseMovePressed = false;
static bool mouseZoomPressed = false;
static int lastX=0, lastY=0, lastZoom=0;
static bool fullScreen = false;




// ------------------------------------------------------------------------------------------------------------
// i/o and some stuff
// ------------------------------------------------------------------------------------------------------------
void loadPN (const std::string & filename , std::vector< Vec3 > & o_positions , std::vector< Vec3 > & o_normals ) {
    unsigned int surfelSize = 6;
    FILE * in = fopen (filename.c_str (), "rb");
    if (in == NULL) {
        std::cout << filename << " is not a valid PN file." << std::endl;
        return;
    }
    size_t READ_BUFFER_SIZE = 1000; // for example...
    float * pn = new float[surfelSize*READ_BUFFER_SIZE];
    o_positions.clear ();
    o_normals.clear ();
    while (!feof (in)) {
        unsigned numOfPoints = fread (pn, 4, surfelSize*READ_BUFFER_SIZE, in);
        for (unsigned int i = 0; i < numOfPoints; i += surfelSize) {
            o_positions.push_back (Vec3 (pn[i], pn[i+1], pn[i+2]));
            o_normals.push_back (Vec3 (pn[i+3], pn[i+4], pn[i+5]));
        }

        if (numOfPoints < surfelSize*READ_BUFFER_SIZE) break;
    }
    fclose (in);
    delete [] pn;
}
void savePN (const std::string & filename , std::vector< Vec3 > const & o_positions , std::vector< Vec3 > const & o_normals ) {
    if ( o_positions.size() != o_normals.size() ) {
        std::cout << "The pointset you are trying to save does not contain the same number of points and normals." << std::endl;
        return;
    }
    FILE * outfile = fopen (filename.c_str (), "wb");
    if (outfile == NULL) {
        std::cout << filename << " is not a valid PN file." << std::endl;
        return;
    }
    for(unsigned int pIt = 0 ; pIt < o_positions.size() ; ++pIt) {
        fwrite (&(o_positions[pIt]) , sizeof(float), 3, outfile);
        fwrite (&(o_normals[pIt]) , sizeof(float), 3, outfile);
    }
    fclose (outfile);
}
void scaleAndCenter( std::vector< Vec3 > & io_positions ) {
    Vec3 bboxMin( FLT_MAX , FLT_MAX , FLT_MAX );
    Vec3 bboxMax( FLT_MIN , FLT_MIN , FLT_MIN );
    for(unsigned int pIt = 0 ; pIt < io_positions.size() ; ++pIt) {
        for( unsigned int coord = 0 ; coord < 3 ; ++coord ) {
            bboxMin[coord] = std::min<float>( bboxMin[coord] , io_positions[pIt][coord] );
            bboxMax[coord] = std::max<float>( bboxMax[coord] , io_positions[pIt][coord] );
        }
    }
    Vec3 bboxCenter = (bboxMin + bboxMax) / 2.f;
    float bboxLongestAxis = std::max<float>( bboxMax[0]-bboxMin[0] , std::max<float>( bboxMax[1]-bboxMin[1] , bboxMax[2]-bboxMin[2] ) );
    for(unsigned int pIt = 0 ; pIt < io_positions.size() ; ++pIt) {
        io_positions[pIt] = (io_positions[pIt] - bboxCenter) / bboxLongestAxis;
    }
}

void applyRandomRigidTransformation( std::vector< Vec3 > & io_positions , std::vector< Vec3 > & io_normals ) {
    srand(time(NULL));
    Mat3 R = Mat3::RandRotation();
    Vec3 t = Vec3::Rand(1.f);
    for(unsigned int pIt = 0 ; pIt < io_positions.size() ; ++pIt) {
        io_positions[pIt] = R * io_positions[pIt] + t;
        io_normals[pIt] = R * io_normals[pIt];
    }
}

void subsample( std::vector< Vec3 > & i_positions , std::vector< Vec3 > & i_normals , float minimumAmount = 0.1f , float maximumAmount = 0.2f ) {
    std::vector< Vec3 > newPos , newNormals;
    std::vector< unsigned int > indices(i_positions.size());
    for( unsigned int i = 0 ; i < indices.size() ; ++i ) indices[i] = i;
    srand(time(NULL));
    std::random_shuffle(indices.begin() , indices.end());
    unsigned int newSize = indices.size() * (minimumAmount + (maximumAmount-minimumAmount)*(float)(rand()) / (float)(RAND_MAX));
    newPos.resize( newSize );
    newNormals.resize( newSize );
    for( unsigned int i = 0 ; i < newPos.size() ; ++i ) {
        newPos[i] = i_positions[ indices[i] ];
        newNormals[i] = i_normals[ indices[i] ];
    }
    i_positions = newPos;
    i_normals = newNormals;
}

bool save( const std::string & filename , std::vector< Vec3 > & vertices , std::vector< unsigned int > & triangles ) {
    std::ofstream myfile;
    myfile.open(filename.c_str());
    if (!myfile.is_open()) {
        std::cout << filename << " cannot be opened" << std::endl;
        return false;
    }

    myfile << "OFF" << std::endl;

    unsigned int n_vertices = vertices.size() , n_triangles = triangles.size()/3;
    myfile << n_vertices << " " << n_triangles << " 0" << std::endl;

    for( unsigned int v = 0 ; v < n_vertices ; ++v ) {
        myfile << vertices[v][0] << " " << vertices[v][1] << " " << vertices[v][2] << std::endl;
    }
    for( unsigned int f = 0 ; f < n_triangles ; ++f ) {
        myfile << 3 << " " << triangles[3*f] << " " << triangles[3*f+1] << " " << triangles[3*f+2];
        myfile << std::endl;
    }
    myfile.close();
    return true;
}



// ------------------------------------------------------------------------------------------------------------
// rendering.
// ------------------------------------------------------------------------------------------------------------

void initLight () {
    GLfloat light_position1[4] = {22.0f, 16.0f, 50.0f, 0.0f};
    GLfloat direction1[3] = {-52.0f,-16.0f,-50.0f};
    GLfloat color1[4] = {1.0f, 1.0f, 1.0f, 1.0f};
    GLfloat ambient[4] = {0.3f, 0.3f, 0.3f, 0.5f};

    glLightfv (GL_LIGHT1, GL_POSITION, light_position1);
    glLightfv (GL_LIGHT1, GL_SPOT_DIRECTION, direction1);
    glLightfv (GL_LIGHT1, GL_DIFFUSE, color1);
    glLightfv (GL_LIGHT1, GL_SPECULAR, color1);
    glLightModelfv (GL_LIGHT_MODEL_AMBIENT, ambient);
    glEnable (GL_LIGHT1);
    glEnable (GL_LIGHTING);
}

void init () {
    camera.resize (SCREENWIDTH, SCREENHEIGHT);
    initLight ();
    glDisable(GL_CULL_FACE);
    glDepthFunc (GL_LESS);
    glEnable (GL_DEPTH_TEST);
    glClearColor (0.2f, 0.2f, 0.3f, 1.0f);
    glEnable(GL_COLOR_MATERIAL);
}

// Remplacer l'ancienne computeVertexNormals par celle-ci
void computeVertexNormals(const std::vector<Vec3> &positions,
                          const std::vector<unsigned int> &triangles,
                          std::vector<Vec3> &normalsOut)
{
    normalsOut.assign(positions.size(), Vec3(0,0,0));

    for (size_t t = 0; t + 2 < triangles.size(); t += 3) {
        unsigned int i0 = triangles[t];
        unsigned int i1 = triangles[t+1];
        unsigned int i2 = triangles[t+2];

        // sécurité indices
        if (i0 >= positions.size() || i1 >= positions.size() || i2 >= positions.size()) continue;

        const Vec3 &p0 = positions[i0];
        const Vec3 &p1 = positions[i1];
        const Vec3 &p2 = positions[i2];

        Vec3 n = Vec3::cross(p1 - p0, p2 - p0);
        // si la normale de face est nulle, on skip
        float nl2 = n.squareLength();
        if (nl2 <= 1e-12f) continue;
        n /= sqrtf(nl2); // normalize

        normalsOut[i0] += n;
        normalsOut[i1] += n;
        normalsOut[i2] += n;
    }

    // normalize per-vertex normals
    for (size_t v = 0; v < normalsOut.size(); ++v) {
        float l2 = normalsOut[v].squareLength();
        if (l2 > 1e-12f) {
            normalsOut[v] /= sqrtf(l2);
        } else {
            // fallback normal
            normalsOut[v] = Vec3(0.0f, 1.0f, 0.0f);
        }
    }
}



// void computeVertexNormals(const std::vector<Vec3> &positions,
//                           const std::vector<unsigned int> &triangles,
//                           std::vector<Vec3> &normalsOut)
// {
//     normalsOut.assign(positions.size(), Vec3(0,0,0));

//     for (size_t t = 0; t < triangles.size(); t += 3) {
//         unsigned int i0 = triangles[t];
//         unsigned int i1 = triangles[t+1];
//         unsigned int i2 = triangles[t+2];

//         const Vec3 &p0 = positions[i0];
//         const Vec3 &p1 = positions[i1];
//         const Vec3 &p2 = positions[i2];

//         Vec3 n = Vec3::cross(p1 - p0, p2 - p0);
//         n.normalize();

//         normalsOut[i0] += n;
//         normalsOut[i1] += n;
//         normalsOut[i2] += n;
//     }
// }

void drawTriangleMesh(const std::vector<Vec3> &positions,
                      const std::vector<unsigned int> &triangles,
                      const std::vector<Vec3> &normals)
{
    glBegin(GL_TRIANGLES);
    for (size_t t = 0; t < triangles.size(); t += 3) {
        unsigned int i0 = triangles[t];
        unsigned int i1 = triangles[t+1];
        unsigned int i2 = triangles[t+2];

        glNormal3f(normals[i0][0], normals[i0][1], normals[i0][2]);
        glVertex3f(positions[i0][0], positions[i0][1], positions[i0][2]);

        glNormal3f(normals[i1][0], normals[i1][1], normals[i1][2]);
        glVertex3f(positions[i1][0], positions[i1][1], positions[i1][2]);

        glNormal3f(normals[i2][0], normals[i2][1], normals[i2][2]);
        glVertex3f(positions[i2][0], positions[i2][1], positions[i2][2]);
    }
    glEnd();
}

void drawPointSet( std::vector< Vec3 > const & i_positions , std::vector< Vec3 > const & i_normals ) {
    glBegin(GL_POINTS);
    for(unsigned int pIt = 0 ; pIt < i_positions.size() ; ++pIt) {
        glNormal3f( i_normals[pIt][0] , i_normals[pIt][1] , i_normals[pIt][2] );
        glVertex3f( i_positions[pIt][0] , i_positions[pIt][1] , i_positions[pIt][2] );
    }
    glEnd();
}


void draw () {
    glPointSize(2); // for example...
    //glPolygonMode(GL_FRONT_AND_BACK, GL_LINE);

    glColor3f(0.8,0.8,1);

    std::vector<Vec3> meshNormals;
    computeVertexNormals(meshVerts, meshTris, meshNormals);

    // affichage
    drawTriangleMesh(meshVerts, meshTris, meshNormals);

    //drawPointSet(positions , normals);

    glColor3f(1,0.5,0.5);
    //drawPointSet(positions2 , normals2);
}

void display () {
    glLoadIdentity ();
    glClear (GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    camera.apply ();
    draw ();
    glFlush ();
    glutSwapBuffers ();
}

void idle () {
    glutPostRedisplay ();
}

void key (unsigned char keyPressed, int x, int y) {
    switch (keyPressed) {
    case 'f':
        if (fullScreen == true) {
            glutReshapeWindow (SCREENWIDTH, SCREENHEIGHT);
            fullScreen = false;
        } else {
            glutFullScreen ();
            fullScreen = true;
        }
        break;

    case 'w':
        GLint polygonMode[2];
        glGetIntegerv(GL_POLYGON_MODE, polygonMode);
        if(polygonMode[0] != GL_FILL)
            glPolygonMode (GL_FRONT_AND_BACK, GL_FILL);
        else
            glPolygonMode (GL_FRONT_AND_BACK, GL_LINE);
        break;

    default:
        break;
    }
    idle ();
}

void mouse (int button, int state, int x, int y) {
    if (state == GLUT_UP) {
        mouseMovePressed = false;
        mouseRotatePressed = false;
        mouseZoomPressed = false;
    } else {
        if (button == GLUT_LEFT_BUTTON) {
            camera.beginRotate (x, y);
            mouseMovePressed = false;
            mouseRotatePressed = true;
            mouseZoomPressed = false;
        } else if (button == GLUT_RIGHT_BUTTON) {
            lastX = x;
            lastY = y;
            mouseMovePressed = true;
            mouseRotatePressed = false;
            mouseZoomPressed = false;
        } else if (button == GLUT_MIDDLE_BUTTON) {
            if (mouseZoomPressed == false) {
                lastZoom = y;
                mouseMovePressed = false;
                mouseRotatePressed = false;
                mouseZoomPressed = true;
            }
        }
    }
    idle ();
}

void motion (int x, int y) {
    if (mouseRotatePressed == true) {
        camera.rotate (x, y);
    }
    else if (mouseMovePressed == true) {
        camera.move ((x-lastX)/static_cast<float>(SCREENWIDTH), (lastY-y)/static_cast<float>(SCREENHEIGHT), 0.0);
        lastX = x;
        lastY = y;
    }
    else if (mouseZoomPressed == true) {
        camera.zoom (float (y-lastZoom)/SCREENHEIGHT);
        lastZoom = y;
    }
}


void reshape(int w, int h) {
    camera.resize (w, h);
}

void projectPointOnPlane( Vec3 const & point , Vec3 const & planePoint , Vec3 const & planeNormal , Vec3 & projectedPoint ) {
    Vec3 v = point - planePoint;
    float dist = Vec3::dot( v , planeNormal );
    projectedPoint = point - dist * planeNormal;
}   
void HPSS(Vec3 inputPoint,Vec3 & outputPoint,Vec3 & outputNormal,std::vector< Vec3 > const & positions,std::vector< Vec3 > const & normals,BasicANNkdTree const & kdtree, int kernel_type,float radius,unsigned int nbIterations,unsigned int knn) {

    ANNidxArray id_nearest_neighbors = new ANNidx[ knn ];
    ANNdistArray square_distances_to_neighbors = new ANNdist[ knn ]; 

    Vec3 currentPt = inputPoint;
    Vec3 currentNormal(0.0f,0.0f,0.0f);

    const float sigma2 = radius * radius;

    for(unsigned int it = 0; it < nbIterations; ++it) {

        kdtree.knearest( currentPt , static_cast<int>(knn) , id_nearest_neighbors , square_distances_to_neighbors );

        float totalWeight = 0.0f;
        Vec3 centroid(0.0f, 0.0f, 0.0f);
        Vec3 avgNormal(0.0f, 0.0f, 0.0f);

        for (unsigned int i = 0; i < knn; ++i) {
            ANNidx idx = id_nearest_neighbors[i];

            Vec3 diff = positions[idx] - currentPt;
            float d2 = Vec3::dot(diff, diff);
            float d = sqrtf(d2); 
            float gaussWeight = std::exp( - (d * d) / sigma2 );

            Vec3 ni = normals[idx];
            ni.normalize();

            Vec3 proj;
            projectPointOnPlane(currentPt, positions[idx], ni, proj);

            centroid = centroid + gaussWeight * proj;
            avgNormal = avgNormal + gaussWeight * ni;
            totalWeight += gaussWeight;
        }

        centroid = centroid / totalWeight;
        avgNormal = avgNormal / totalWeight;
        avgNormal.normalize();

        Vec3 projected;
        projectPointOnPlane(currentPt, centroid, avgNormal, projected);

        currentPt = projected;
        currentNormal = avgNormal;
    }

    outputPoint = currentPt;
    outputNormal = currentNormal;

    delete [] id_nearest_neighbors;
    delete [] square_distances_to_neighbors;
}


int idx3(int x, int y, int z, int nx, int ny, int nz) {
    return (z * ny + y) * nx + x;
}


bool crosses(float fa, float fb, float eps) {
    if (!std::isfinite(fa) || !std::isfinite(fb)) return false;
    if (fa * fb < 0.0f) return true;
    if (std::fabs(fa) <= eps && std::fabs(fb) > eps) return true;
    if (std::fabs(fb) <= eps && std::fabs(fa) > eps) return true;
    if (std::fabs(fa) <= eps && std::fabs(fb) <= eps) return true;
    return false;
}


void dualContouring(int resolution,
                    std::vector<Vec3> const & positions,
                    std::vector<Vec3> const & normals,
                    BasicANNkdTree const & kdtree,
                    std::vector<Vec3> & outPositions,
                    std::vector<unsigned int> & outTriangles)
{
    // bounding box
    Vec3 bbMin( FLT_MAX,  FLT_MAX,  FLT_MAX );
    Vec3 bbMax(-FLT_MAX, -FLT_MAX, -FLT_MAX );
    for(const Vec3 &p : positions){
        bbMin[0] = std::min(bbMin[0], p[0]);
        bbMin[1] = std::min(bbMin[1], p[1]);
        bbMin[2] = std::min(bbMin[2], p[2]);
        bbMax[0] = std::max(bbMax[0], p[0]);
        bbMax[1] = std::max(bbMax[1], p[1]);
        bbMax[2] = std::max(bbMax[2], p[2]);
    }

    int nx = resolution;
    int ny = resolution;
    int nz = resolution;

    float dx = bbMax[0] - bbMin[0];
    float dy = bbMax[1] - bbMin[1];
    float dz = bbMax[2] - bbMin[2];
    float maxd = std::max(dx, std::max(dy, dz));
    float h = maxd / float(resolution);

    Vec3 gridMin = bbMin;

    std::vector<Vec3> centers(nx * ny * nz);
    for (int k = 0; k < nz; ++k) {
        for (int j = 0; j < ny; ++j) {
            for (int i = 0; i < nx; ++i) {
                Vec3 center = gridMin + Vec3((i + 0.5f) * h, (j + 0.5f) * h, (k + 0.5f) * h);
                centers[idx3(i,j,k,nx,ny,nz)] = center;
            }
        }
    }

    std::vector<float> fValues(nx * ny * nz, 0.0f);
    Vec3 pproj, nproj;
    const float eps = h * 1e-4f;

    for (int k = 0; k < nz; ++k) {
        for (int j = 0; j < ny; ++j) {
            for (int i = 0; i < nx; ++i) {
                int idx = idx3(i,j,k,nx,ny,nz);
                const Vec3 &x = centers[idx];

                HPSS(x, pproj, nproj, positions, normals, kdtree, 0, 0.1, 10, 20);

                if (!std::isfinite(nproj[0]) || !std::isfinite(nproj[1]) || !std::isfinite(nproj[2]) ||
                    nproj.squareLength() < 1e-12f) {
                    nproj = Vec3(0.0f, 1.0f, 0.0f);
                } else {
                    nproj.normalize();
                }

                float f = Vec3::dot(x - pproj, nproj);
                if (!std::isfinite(f)) f = 0.0f;
                fValues[idx] = f;
            }
        }
    }

    outPositions.clear();
    outTriangles.clear();
    outPositions.reserve((nx*ny*nz)/2); 
    outTriangles.reserve((nx*ny*nz)/2 * 6);

    auto pushQuadXY = [&](const Vec3 &center, float sx, float sy){

        Vec3 v0 = center + Vec3(-sx, -sy, 0.0f);
        Vec3 v1 = center + Vec3( sx, -sy, 0.0f);
        Vec3 v2 = center + Vec3( sx,  sy, 0.0f);
        Vec3 v3 = center + Vec3(-sx,  sy, 0.0f);
        unsigned int base = (unsigned int)outPositions.size();
        outPositions.push_back(v0);
        outPositions.push_back(v1);
        outPositions.push_back(v2);
        outPositions.push_back(v3);
        outTriangles.push_back(base+0);
        outTriangles.push_back(base+1);
        outTriangles.push_back(base+2);
        outTriangles.push_back(base+0);
        outTriangles.push_back(base+2);
        outTriangles.push_back(base+3);
    };

    auto pushQuadYZ = [&](const Vec3 &center, float sy, float sz){

        Vec3 v0 = center + Vec3(0.0f, -sy, -sz);
        Vec3 v1 = center + Vec3(0.0f,  sy, -sz);
        Vec3 v2 = center + Vec3(0.0f,  sy,  sz);
        Vec3 v3 = center + Vec3(0.0f, -sy,  sz);
        unsigned int base = (unsigned int)outPositions.size();
        outPositions.push_back(v0);
        outPositions.push_back(v1);
        outPositions.push_back(v2);
        outPositions.push_back(v3);
        outTriangles.push_back(base+0);
        outTriangles.push_back(base+1);
        outTriangles.push_back(base+2);
        outTriangles.push_back(base+0);
        outTriangles.push_back(base+2);
        outTriangles.push_back(base+3);
    };

    auto pushQuadXZ = [&](const Vec3 &center, float sx, float sz){

        Vec3 v0 = center + Vec3(-sx, 0.0f, -sz);
        Vec3 v1 = center + Vec3( sx, 0.0f, -sz);
        Vec3 v2 = center + Vec3( sx, 0.0f,  sz);
        Vec3 v3 = center + Vec3(-sx, 0.0f,  sz);
        unsigned int base = (unsigned int)outPositions.size();
        outPositions.push_back(v0);
        outPositions.push_back(v1);
        outPositions.push_back(v2);
        outPositions.push_back(v3);
        outTriangles.push_back(base+0);
        outTriangles.push_back(base+1);
        outTriangles.push_back(base+2);
        outTriangles.push_back(base+0);
        outTriangles.push_back(base+2);
        outTriangles.push_back(base+3);
    };


    const float half = 0.5f * h;


    for (int i = 0; i < nx - 1; ++i) {
        for (int j = 0; j < ny; ++j) {
            for (int k = 0; k < nz; ++k) {
                int a = idx3(i, j, k, nx, ny, nz);
                int b = idx3(i+1, j, k, nx, ny, nz);
                if (crosses(fValues[a], fValues[b],eps)) {
                    Vec3 faceCenter = gridMin + Vec3((i+1) * h, (j + 0.5f) * h, (k + 0.5f) * h);
                    pushQuadYZ(faceCenter, half, half);
                }
            }
        }
    }

    for (int i = 0; i < nx; ++i) {
        for (int j = 0; j < ny - 1; ++j) {
            for (int k = 0; k < nz; ++k) {
                int a = idx3(i, j, k, nx, ny, nz);
                int b = idx3(i, j+1, k, nx, ny, nz);
                if (crosses(fValues[a], fValues[b],eps)) {
                    Vec3 faceCenter = gridMin + Vec3((i + 0.5f) * h, (j+1) * h, (k + 0.5f) * h);
                    pushQuadXZ(faceCenter, half, half);
                }
            }
        }
    }

    for (int i = 0; i < nx; ++i) {
        for (int j = 0; j < ny; ++j) {
            for (int k = 0; k < nz - 1; ++k) {
                int a = idx3(i, j, k, nx, ny, nz);
                int b = idx3(i, j, k+1, nx, ny, nz);
                if (crosses(fValues[a], fValues[b],eps)) {
                    Vec3 faceCenter = gridMin + Vec3((i + 0.5f) * h, (j + 0.5f) * h, (k+1) * h);
                    pushQuadXY(faceCenter, half, half);
                }
            }
        }
    }
}


int main (int argc, char ** argv) {
    if (argc > 2) {
        exit (EXIT_FAILURE);
    }
    glutInit (&argc, argv);
    glutInitDisplayMode (GLUT_RGBA | GLUT_DEPTH | GLUT_DOUBLE);
    glutInitWindowSize (SCREENWIDTH, SCREENHEIGHT);
    window = glutCreateWindow ("tp point processing");

    init ();
    glutIdleFunc (idle);
    glutDisplayFunc (display);
    glutKeyboardFunc (key);
    glutReshapeFunc (reshape);
    glutMotionFunc (motion);
    glutMouseFunc (mouse);
    key ('?', 0, 0);
    {
        // Load a first pointset, and build a kd-tree:
        loadPN("pointsets/dino.pn" , positions , normals);

        BasicANNkdTree kdtree;
        kdtree.build(positions);

        // Create a second pointset that is artificial, and project it on pointset1 using MLS techniques:
        positions2.resize( 20000 );
        normals2.resize(positions2.size());
        for( unsigned int pIt = 0 ; pIt < positions2.size() ; ++pIt ) {
            positions2[pIt] = Vec3(
                        -0.6 + 1.2 * (double)(rand())/(double)(RAND_MAX),
                        -0.6 + 1.2 * (double)(rand())/(double)(RAND_MAX),
                        -0.6 + 1.2 * (double)(rand())/(double)(RAND_MAX)
                        );
            positions2[pIt].normalize();
            positions2[pIt] = 0.6 * positions2[pIt];
        }


        // TP1
        // for( unsigned int pIt = 0 ; pIt < positions2.size() ; ++pIt ){
        //     Vec3 outputPoint , outputNormal;
        //     HPSS(positions2[pIt] , outputPoint , outputNormal , positions , normals , kdtree , 0 , 0.1f, 2,50);

        //     positions2[pIt] = outputPoint;
        //     normals2[pIt] = outputNormal;
        // }


        //TP2


        int resolution = 64;
        dualContouring(resolution, positions, normals, kdtree, meshVerts, meshTris);

        std::cout << "Generated mesh: " << meshVerts.size() << " vertices, " << meshTris.size()/3 << " triangles." << std::endl;

    }

    glutMainLoop ();
    return EXIT_SUCCESS;
}

