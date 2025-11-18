using System.Collections;
using System.Collections.Generic;
using UnityEngine;

// Check this out we can require components be on a game object!
[RequireComponent(typeof(MeshFilter))]

public class BParticleSimMesh : MonoBehaviour
{
    public struct BSpring
    {
        public float kd;                        // damping coefficient
        public float ks;                        // spring coefficient
        public float restLength;                // rest length of this spring
        public int attachedParticle;            // index of the attached other particle (use me wisely to avoid doubling springs and sprign calculations)
    }

    public struct BContactSpring
    {
        public float kd;                        // damping coefficient
        public float ks;                        // spring coefficient
        public float restLength;                // rest length of this spring (think about this ... may not even be needed o_0
        public Vector3 attachPoint;             // the attached point on the contact surface
    }

    public struct BParticle
    {
        public Vector3 position;                // position information
        public Vector3 velocity;                // velocity information
        public float mass;                      // mass information
        public BContactSpring contactSpring;    // Special spring for contact forces
        public bool attachedToContact;          // is thi sparticle currently attached to a contact (ground plane contact)
        public List<BSpring> attachedSprings;   // all attached springs, as a list in case we want to modify later fast
        public Vector3 currentForces;           // accumulate forces here on each step        
    }

    public struct BPlane
    {
        public Vector3 position;                // plane position
        public Vector3 normal;                  // plane normal
    }

    public float contactSpringKS = 1000.0f;     // contact spring coefficient with default 1000
    public float contactSpringKD = 20.0f;       // contact spring daming coefficient with default 20

    public float defaultSpringKS = 100.0f;      // default spring coefficient with default 100
    public float defaultSpringKD = 1.0f;        // default spring daming coefficient with default 1

    public bool debugRender = false;            // To render or not to render


    /*** 
     * I've given you all of the above to get you started
     * Here you need to publicly provide the:
     * - the ground plane transform (Transform)
     * - handlePlaneCollisions flag (bool)
     * - particle mass (float)
     * - useGravity flag (bool)
     * - gravity value (Vector3)
     * Here you need to privately provide the:
     * - Mesh (Mesh)
     * - array of particles (BParticle[])
     * - the plane (BPlane)
     ***/



    /// <summary>
    /// Init everything
    /// HINT: in particular you should probbaly handle the mesh, init all the particles, and the ground plane
    /// HINT 2: I'd for organization sake put the init particles and plane stuff in respective functions
    /// HINT 3: Note that mesh vertices when accessed from the mesh filter are in local coordinates.
    ///         This script will be on the object with the mesh filter, so you can use the functions
    ///         transform.TransformPoint and transform.InverseTransformPoint accordingly 
    ///         (you need to operate on world coordinates, and render in local)
    /// HINT 4: the idea here is to make a mathematical particle object for each vertex in the mesh, then connect
    ///         each particle to every other particle. Be careful not to double your springs! There is a simple
    ///         inner loop approach you can do such that you attached exactly one spring to each particle pair
    ///         on initialization. Then when updating you need to remember a particular trick about the spring forces
    ///         generated between particles. 
    /// </summary>

    // public inspector fields
    public Transform groundPlaneTransform;
    public bool handlePlaneCollisions = true;
    public float particleMass = 1f;
    public bool useGravity = true;
    public Vector3 gravityValue = new Vector3(0, -9.8f, 0);

    Mesh meshRef;
    BParticle[] particles;
    BPlane groundPlane;
    Vector3[] baseVertices;

    void Start()
    { // getting mesh references and storing the vertices
        meshRef = GetComponent<MeshFilter>().mesh;
        baseVertices = meshRef.vertices;

        InitPlane();
        InitParticles();
        InitSprings();
    }

    void InitPlane()
    {
        if (groundPlaneTransform == null)
            return;
        // storing plane point and normal
        groundPlane.position = groundPlaneTransform.position;
        groundPlane.normal = groundPlaneTransform.up.normalized;
    }

    void InitParticles()
    {
        int n = baseVertices.Length;
        particles = new BParticle[n];

        for (int i = 0; i < n; i++)
        {
            particles[i].position = transform.TransformPoint(baseVertices[i]);
            particles[i].velocity = Vector3.zero;
            particles[i].mass = particleMass;
            particles[i].attachedSprings = new List<BSpring>();
            particles[i].attachedToContact = false;
            particles[i].currentForces = Vector3.zero;
        }
    }

    void InitSprings()
    {
        int n = particles.Length;

        for (int i = 0; i < n; i++)
        {
            for (int j = i + 1; j < n; j++)
            {
                BSpring s = new BSpring();
                s.ks = defaultSpringKS;
                s.kd = defaultSpringKD;

                float dist = Vector3.Distance(particles[i].position, particles[j].position);
                s.restLength = dist;

                s.attachedParticle = j;
                particles[i].attachedSprings.Add(s);

                BSpring mirror = s;
                mirror.attachedParticle = i;
                particles[j].attachedSprings.Add(mirror);
            }
        }
    }

    void ResetForces()
    {
        for (int i = 0; i < particles.Length; i++)
            // clearing forces each frame
            particles[i].currentForces = Vector3.zero;
    }

    void ApplyGravity()
    {
        if (!useGravity)
            return;

        for (int i = 0; i < particles.Length; i++)
            // adding the gravity force
            particles[i].currentForces += gravityValue * particles[i].mass;
    }

    void ApplySpringForces()
    {
        for (int i = 0; i < particles.Length; i++)
        {
            var p = particles[i];

            for (int s = 0; s < p.attachedSprings.Count; s++)
            {
                BSpring spring = p.attachedSprings[s];
                int j = spring.attachedParticle;

                // avoid double-applying forces for the same pair (i,j)
                if (i > j)
                    continue;

                // Positions of both the particles
                Vector3 xi = particles[i].position;
                Vector3 xj = particles[j].position;
                // Velocity of both the particles
                Vector3 vi = particles[i].velocity;
                Vector3 vj = particles[j].velocity;

                Vector3 deltaX = xi - xj;
                // distance between particles
                float dist = deltaX.magnitude;
                if (dist == 0f)
                    continue;

                Vector3 dir = deltaX / dist;

                // NOTE: match assignment formula: ks((l - |xi-xj|) * dir) - kd((vi-vj)·dir)dir
                float stretch = spring.restLength - dist;
                float relVel = Vector3.Dot(vi - vj, dir);

                Vector3 force = spring.ks * stretch * dir - spring.kd * relVel * dir;

                // applying force to one particle and opposite to another
                particles[i].currentForces += force;
                particles[j].currentForces -= force;
            }
        }
    }

    void ApplyContactForces()
    {
        if (!handlePlaneCollisions)
            return;

        for (int i = 0; i < particles.Length; i++)
        {
            Vector3 pos = particles[i].position;
            Vector3 n = groundPlane.normal;
            float d = Vector3.Dot(pos - groundPlane.position, n);

            if (d < 0f)
            {
                if (!particles[i].attachedToContact)
                {
                    particles[i].attachedToContact = true;

                    BContactSpring cs = new BContactSpring();
                    cs.ks = contactSpringKS;
                    cs.kd = contactSpringKD;
                    cs.attachPoint = pos - d * n;
                    cs.restLength = 0f;

                    particles[i].contactSpring = cs;
                }

                var c = particles[i].contactSpring;
                Vector3 xp = particles[i].position;
                Vector3 xg = c.attachPoint;

                Vector3 penVec = xp - xg;
                float depth = Vector3.Dot(penVec, n);

                Vector3 fs = -c.ks * depth * n;

                float vn = Vector3.Dot(particles[i].velocity, n);
                Vector3 fd = -c.kd * vn * n;

                particles[i].currentForces += fs + fd;
            }
            else
            {
                particles[i].attachedToContact = false;
                particles[i].contactSpring = default(BContactSpring);
            }
        }
    }

    void Integrate(float dt)
    {
        for (int i = 0; i < particles.Length; i++)
        {
            Vector3 v = particles[i].velocity;
            Vector3 f = particles[i].currentForces;
            // Updating velocity and position
            v += (f / particles[i].mass) * dt;
            particles[i].velocity = v;

            particles[i].position += v * dt;
        }
    }

    void UpdateMesh()
    {
        Vector3[] newVerts = new Vector3[particles.Length];

        for (int i = 0; i < particles.Length; i++)
            newVerts[i] = transform.InverseTransformPoint(particles[i].position);

        meshRef.vertices = newVerts;
        // updating normals and mesh bounds
        meshRef.RecalculateNormals();
        meshRef.RecalculateBounds();
    }

    void FixedUpdate()
    {
        float dt = Time.fixedDeltaTime;

        ResetForces();
        // Adding forces and gravity
        ApplyGravity();
        ApplySpringForces();
        ApplyContactForces();
        // Moving the particles and redrawing mesh
        Integrate(dt);
        UpdateMesh();
    }

    public void Update()
    {
        
        if (debugRender && particles != null)
        {
            for (int i = 0; i < particles.Length; i++)
            {
                Debug.DrawLine(particles[i].position,
                                particles[i].position + particles[i].currentForces * 0.001f,
                                Color.blue);

                foreach (var s in particles[i].attachedSprings)
                {
                    Debug.DrawLine(particles[i].position,
                                    particles[s.attachedParticle].position,
                                    Color.red);
                }
            }
        }
    }
}
