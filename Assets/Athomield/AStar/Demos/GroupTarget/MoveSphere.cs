using System.Collections;
using System.Collections.Generic;
using Unity.Entities;
using Unity.Transforms;
using UnityEngine;

namespace Athomield.AStar.Demos
{
    public class MoveSphere : MonoBehaviour
    {
        private EntityManager EM;
        private Entity SphereEntity;

        private float Speed = 10;
        // Start is called before the first frame update
        void Start()
        {
            StartCoroutine(Init());
        }

        IEnumerator Init()
        {
            yield return new WaitForSeconds(1);
            EM = World.DefaultGameObjectInjectionWorld.EntityManager;
            var q = EM.CreateEntityQuery(ComponentType.ReadOnly<ASTestSphere>());
            SphereEntity = q.GetSingletonEntity();
            q.Dispose();
        }

        // Update is called once per frame
        void Update()
        {
            EM = World.DefaultGameObjectInjectionWorld.EntityManager;

            if (EM.Exists(SphereEntity))
            {
                LocalTransform lt = EM.GetComponentData<LocalTransform>(SphereEntity);

                if (Input.GetKey(KeyCode.RightArrow))
                {
                    lt.Position.x += Time.deltaTime * Speed;
                    EM.SetComponentData(SphereEntity, lt);
                }

                if (Input.GetKey(KeyCode.LeftArrow))
                {
                    lt.Position.x += Time.deltaTime * -Speed;
                    EM.SetComponentData(SphereEntity, lt);
                }

                if (Input.GetKey(KeyCode.UpArrow))
                {
                    lt.Position.z += Time.deltaTime * Speed;
                    EM.SetComponentData(SphereEntity, lt);
                }

                if (Input.GetKey(KeyCode.DownArrow))
                {
                    lt.Position.z += Time.deltaTime * -Speed;
                    EM.SetComponentData(SphereEntity, lt);
                }
            }
        }
    }
}
