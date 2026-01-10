using System;
using UnityEngine;

// these are used to make building paths easier 
// can be used by an editor script to automatically put the nodes together with easy setup in editor
public class MoveNodeVisualizer : MonoBehaviour
{
    public MoveNodeVisualizer nextMoveNode;

    public bool showGizmo = true;
    [SerializeField] private Mesh gizmoMesh;

    void OnDrawGizmos()
    {
        Gizmos.color = SetGizmoColor(Color.yellow);
        Gizmos.DrawSphere(transform.position, 0.25f);
        
        Gizmos.color = SetGizmoColor(Color.green);
        Gizmos.DrawMesh(gizmoMesh, transform.position, transform.rotation);

        if(nextMoveNode != null)
        {
            //draw line to next node
            Gizmos.DrawLine(transform.position, nextMoveNode.transform.position);
        }
    }

    Color SetGizmoColor(Color newColor)
    {
        newColor.a = 0.5f;
        return newColor;
    }
}
