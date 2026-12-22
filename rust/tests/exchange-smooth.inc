#declare smooth_mesh = mesh2 {
vertex_vectors {
4,
<13, 2.5, -1>,
<10, 0.5, -2>,
<10, 0.5, -1>,
<10.25, -0.5, -1.5>
}
normal_vectors {
4,
<1, 0, 0>,
<0, 1, 0>,
<0, 0, 1>,
<-1, 0, 0>
}
face_indices {
2,
<0, 1, 2>,
<1, 3, 2>
}

}
#declare smooth = object {
   smooth_mesh
   texture {
      pigment {color rgb<0.5, 0.25, 1>}
      finish  {phong 0.2  diffuse 0.6}
    }
}
