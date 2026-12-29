#include <cstring>
#include <cmath>
extern "C" void rmul_intersections_fast(int n,const double* start,const double* end,const double* normals,const double* offsets,const int* lengths,int nlayers,unsigned char* out) {
  std::memset(out,0,(size_t)n);
  int base=0;
  for(int l=0;l<nlayers;l++) {
    int m=lengths[l];
    for(int i=0;i<n;i++) {
      if(out[i]) continue;
      const double sx=start[3*i],sy=start[3*i+1],sz=start[3*i+2];
      const double dx=end[3*i]-sx,dy=end[3*i+1]-sy,dz=end[3*i+2]-sz;
      // Packed CAD prisms end in the two Z halfspaces. Reject only
      // segments whose entire Z interval misses the layer, with margin.
      const double lo=offsets[base+m-2],hi=-offsets[base+m-1];
      if ((sz<lo-1e-6 && end[3*i+2]<lo-1e-6) ||
          (sz>hi+1e-6 && end[3*i+2]>hi+1e-6)) continue;
      double lower=0.0,upper=1.0; bool possible=true;
      for(int k=0;k<m;k++) {
        const double nx=normals[3*(base+k)],ny=normals[3*(base+k)+1],nz=normals[3*(base+k)+2];
        const double value=sx*nx+sy*ny+sz*nz+offsets[base+k];
        const double slope=dx*nx+dy*ny+dz*nz;
        if(slope>1e-12) { double cross=-value/slope; if(cross<upper) upper=cross; if(lower>upper){possible=false;break;} }
        else if(slope< -1e-12) { double cross=-value/slope; if(cross>lower) lower=cross; if(lower>upper){possible=false;break;} }
        else if(value>1e-6) { possible=false; break; }
      }
      if(possible && lower<=upper) out[i]=1;
    }
    base+=m;
  }
}