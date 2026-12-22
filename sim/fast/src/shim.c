// The small part of MuJoCo the simulator needs. Model layout stays on the C side.
#include <mujoco/mujoco.h>
#include <string.h>
#include <stdio.h>

typedef struct {
  double *qpos, *qvel, *ctrl, *geom_xpos, *xfrc, *time;
  double *friction, *body_mass, *dof_damping, *dof_frictionloss;
  double *body_ipos, *body_inertia;
  float *field;
  int foot[4], trunk, ngeom;
} View;

// Ground: 0 the flat floor, 1 the height field.
void gs_field(mjModel *m, int on) {
  int f = mj_name2id(m, mjOBJ_GEOM, "ground");
  for (int g = 0; g < m->ngeom; g++) if (m->geom_bodyid[g] == 0) m->geom_contype[g] = (g == f) == (on != 0);
}

mjModel *gs_load(const char *path, double dt, char *err, int n) {
  mjSpec *s = mj_parseXML(path, 0, err, n);
  if (!s) return 0;
  s->compiler.discardvisual = 1;
  s->memory = 1 << 21;
  // Broken ground, off until gs_field turns it on. The Rust side fills it: ground.rs has the same numbers.
  mjsHField *f = mjs_addHField(s);
  mjs_setName(f->element, "ground");
  f->nrow = f->ncol = 161;
  f->size[0] = f->size[1] = 3.2; f->size[2] = 1; f->size[3] = .1;
  static float zero[161 * 161];
  mjs_setFloat(f->userdata, zero, 161 * 161);
  mjsGeom *fg = mjs_addGeom(mjs_findBody(s, "world"), 0);
  mjs_setName(fg->element, "ground");
  fg->type = mjGEOM_HFIELD;
  mjs_setString(fg->hfieldname, "ground");
  fg->pos[2] = -.35;
  mjModel *m = mj_compile(s, 0);
  if (!m) { snprintf(err, n, "%s", mjs_getError(s)); mj_deleteSpec(s); return 0; }
  mj_deleteSpec(s);
  if (m->nq != 19 || m->nv != 18 || m->nu != 12) { snprintf(err, n, "not a Go1 model"); mj_deleteModel(m); return 0; }
  m->opt.timestep = dt;
  // Fewer iterations are unstable when a foot lands: robots blew up 12-32 ms after a restart.
  m->opt.iterations = 20;
  m->opt.ls_iterations = 30;
  m->opt.impratio = 10;
  // Position servos become pure torque motors, as on the motor board.
  for (int i = 0; i < m->nu; i++) {
    memset(m->actuator_gainprm + i * mjNGAIN, 0, sizeof(mjtNum) * mjNGAIN);
    memset(m->actuator_biasprm + i * mjNBIAS, 0, sizeof(mjtNum) * mjNBIAS);
    m->actuator_gainprm[i * mjNGAIN] = 1;
    m->actuator_ctrllimited[i] = 0;
    m->actuator_forcelimited[i] = 0;
  }
  // Robot parts touch the ground only. sim_mcu.py keeps self-contact and checks the result.
  for (int g = 0; g < m->ngeom; g++) {
    int robot = m->geom_bodyid[g] != 0;
    m->geom_contype[g] = robot ? 0 : 1;
    m->geom_conaffinity[g] = robot ? 1 : 0;
  }
  gs_field(m, 0);
  return m;
}
// Robot parts touch each other. For getting up, where the legs push past the body.
void gs_self_contact(mjModel *m, int on) {
  for (int g = 0; g < m->ngeom; g++) if (m->geom_bodyid[g] && (m->geom_conaffinity[g] || m->geom_contype[g])) m->geom_contype[g] = on ? 2 : 0, m->geom_conaffinity[g] = on ? 3 : 1;
}
mjModel *gs_copy(const mjModel *m) { return mj_copyModel(0, m); }
mjData *gs_data(const mjModel *m) { return mj_makeData(m); }
void gs_free(mjModel *m, mjData *d) { mj_deleteData(d); mj_deleteModel(m); }
void gs_step(const mjModel *m, mjData *d) { mj_step(m, d); }
void gs_reset(const mjModel *m, mjData *d) { mj_resetData(m, d); }
void gs_forward(const mjModel *m, mjData *d) { mj_forward(m, d); }
void gs_quiet(void) { mju_user_warning = 0; }

int gs_view(mjModel *m, mjData *d, View *v) {
  static const char *feet[4] = {"FR", "FL", "RR", "RL"};
  v->qpos = d->qpos; v->qvel = d->qvel; v->ctrl = d->ctrl; v->geom_xpos = d->geom_xpos;
  v->xfrc = d->xfrc_applied; v->time = &d->time;
  v->friction = m->geom_friction; v->body_mass = m->body_mass;
  v->dof_damping = m->dof_damping; v->dof_frictionloss = m->dof_frictionloss;
  v->body_ipos = m->body_ipos; v->body_inertia = m->body_inertia; v->field = m->hfield_data;
  v->trunk = mj_name2id(m, mjOBJ_BODY, "trunk"); v->ngeom = m->ngeom;
  for (int i = 0; i < 4; i++) if ((v->foot[i] = mj_name2id(m, mjOBJ_GEOM, feet[i])) < 0) return -1;
  return v->trunk < 0 ? -1 : 0;
}
// Bits 0-3: feet on the ground, in robot order. Bit 4: the trunk or a leg part above the foot touches it.
int gs_contacts(const mjModel *m, const mjData *d, const View *v) {
  int bits = 0;
  for (int i = 0; i < d->ncon; i++) {
    if (d->contact[i].dist > 0.001) continue;
    int g = d->contact[i].geom[0], h = d->contact[i].geom[1];
    if (m->geom_bodyid[g] && m->geom_bodyid[h]) continue;
    int r = m->geom_bodyid[g] ? g : h, foot = 0;
    for (int k = 0; k < 4; k++) if (r == v->foot[k]) { bits |= 1 << k; foot = 1; }
    if (!foot) bits |= 16;
  }
  return bits;
}
